"""Named, flange-relative TCP configuration, independent of robot descriptions."""

import copy
import json
import re
import time

import numpy as np
from scipy.spatial.transform import Rotation

_ID = re.compile(r"[A-Za-z][A-Za-z0-9_-]{0,63}\Z")
IDENTITY = {"position": [0.0, 0.0, 0.0], "orientation": [0.0, 0.0, 0.0, 1.0]}


def model_binding(info):
    keys = ("model_geometry_sha256", "joint_names", "tcp_mount_frame", "angle_offsets")
    if any(info.get(key) is None for key in keys):
        raise ValueError("Controller must provide a stable geometry identity for station TCPs")
    return {key: copy.deepcopy(info[key]) for key in keys}


def startup_configuration(text, fallback=None, *, offset=None, orientation=None):
    """One controller-independent CLI contract; station provenance stays outside models."""
    if text is None:
        return fallback if offset is None and orientation is None else None, {}
    if offset is not None or orientation is not None:
        raise ValueError("--tcp-config-json cannot be combined with legacy TCP arguments")
    value = json.loads(text)
    if not isinstance(value, dict) or set(value) != {"tcp", "model_bindings"}:
        raise ValueError("TCP startup JSON requires tcp and model_bindings")
    if not isinstance(value["tcp"], dict) or not isinstance(value["model_bindings"], dict):
        raise ValueError("Invalid TCP startup configuration")
    return value["tcp"], value["model_bindings"]


def verify_startup_bindings(model, bindings):
    for name, binding in bindings.items():
        if name not in model.tcp_configuration.definitions or binding != model_binding(
            model.metadata()
        ):
            raise ValueError(
                f"TCP {name!r} belongs to a different robot model; recalibrate or review migration"
            )


def definition(value):
    if not isinstance(value, dict) or set(value) - {"position", "orientation", "label", "source"}:
        raise ValueError("TCP requires position/orientation and optional label/source")
    try:
        position = np.asarray(value["position"], dtype=float)
        orientation = np.asarray(value["orientation"], dtype=float)
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError("Invalid TCP position or orientation") from exc
    if (
        position.shape != (3,)
        or orientation.shape != (4,)
        or not np.isfinite(np.r_[position, orientation]).all()
        or np.linalg.norm(position) > 1
        or abs(np.linalg.norm(orientation) - 1) > 1e-4
    ):
        raise ValueError("TCP requires finite metres within 1 m and a unit xyzw quaternion")
    result = dict(
        position=position.tolist(), orientation=(orientation / np.linalg.norm(orientation)).tolist()
    )
    for key in ("label", "source"):
        if key in value:
            if not isinstance(value[key], str) or len(value[key]) > 256:
                raise ValueError("TCP label/source must be strings of at most 256 characters")
            result[key] = value[key]
    return result


class TcpConfiguration:
    def __init__(self, mount_frame, config=None):
        config = {} if config is None else config
        if not isinstance(config, dict) or set(config) - {"mount_frame", "active", "definitions"}:
            raise ValueError("TCP config accepts mount_frame, active and definitions")
        if config.get("mount_frame", mount_frame) != mount_frame:
            raise ValueError("TCP mounting frame differs from this robot")
        self.mount_frame = mount_frame
        definitions = config.get("definitions", {})
        if not isinstance(definitions, dict) or len(set(definitions) | {"flange"}) > 32:
            raise ValueError("TCP definitions must be a mapping with at most 32 entries")
        self.definitions = {"flange": copy.deepcopy(IDENTITY)}
        for name, value in definitions.items():
            if not isinstance(name, str) or not _ID.fullmatch(name):
                raise ValueError("Invalid TCP name")
            validated = definition(value)
            if name == "flange" and (
                np.any(validated["position"])
                or not np.allclose(
                    Rotation.from_quat(validated["orientation"]).as_matrix(), np.eye(3), atol=1e-12
                )
            ):
                raise ValueError("The flange TCP is immutable")
            self.definitions[name] = validated
        self.active = config.get("active", "flange")
        if not isinstance(self.active, str) or self.active not in self.definitions:
            raise ValueError("Active TCP is not defined")

    def snapshot(self):
        return copy.deepcopy(
            dict(mount_frame=self.mount_frame, active=self.active, definitions=self.definitions)
        )

    def matrix(self):
        value = self.definitions[self.active]
        result = np.eye(4)
        result[:3, :3] = Rotation.from_quat(value["orientation"]).as_matrix()
        result[:3, 3] = value["position"]
        return result

    def changed(self, *, tool=None, tcp=None):
        if tool is not None and tcp is not None:
            raise ValueError("Specify either legacy tool or named TCP configuration")
        if tcp is not None:
            if not isinstance(tcp, dict):
                raise ValueError("TCP configuration must be an object")
            config = self.snapshot()
            config.update(tcp)
            return TcpConfiguration(self.mount_frame, config)
        config = self.snapshot()
        if tool is not None:
            # Legacy writes remain explicit, unnamed tool calibration. Never edit flange.
            config["active"] = "custom"
            config["definitions"]["custom"] = definition(tool)
        return TcpConfiguration(self.mount_frame, config)


def initialize_model(model, mount_frame, *, tcp=None, offset=None, orientation=None):
    registry = TcpConfiguration(mount_frame, tcp)
    if offset is not None or orientation is not None:
        if tcp is not None:
            raise ValueError("Explicit TCP arguments cannot be combined with a TCP configuration")
        registry = registry.changed(
            tool=dict(
                position=offset if offset is not None else [0, 0, 0],
                orientation=orientation if orientation is not None else [0, 0, 0, 1],
            )
        )
    apply_model(model, registry)


def apply_model(model, registry):
    model.tcp_configuration = registry
    model.tool_transform = registry.matrix()
    model.tcp_offset = model.tool_transform[:3, 3].copy()


def require_stationary(state):
    """A named TCP transaction never stops, enables or resumes the robot implicitly."""
    age = state.get("feedback_age", float("inf"))
    stamp = state.get("timestamp")
    velocity = np.asarray(state.get("velocities", []), dtype=float)
    if (
        state.get("connected") is not True
        or state.get("errors")
        or not 0 <= age < 0.2
        or (stamp is not None and not -0.5 <= time.time() - stamp < 0.2)
        or not velocity.size
        or not np.isfinite(velocity).all()
        or np.max(np.abs(velocity)) > 0.02
    ):
        raise RuntimeError("Fresh, healthy, stationary feedback is required to change TCP")
    for key in ("action", "operation", "freedrive", "physical_teach"):
        if (state.get(key) or {}).get("active"):
            raise RuntimeError("Stop the active operation before changing TCP")
    if any((state.get("ros2_control") or {}).get(k) for k in ("claimed", "armed", "stopping")):
        raise RuntimeError("Stop and release motion controllers before changing TCP")
