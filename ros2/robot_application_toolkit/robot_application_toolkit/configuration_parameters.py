"""Typed configuration shared by ROS parameter servers and their clients.

No ROS imports or hardware access at import time. Nullable positive settings use
zero as the disabled/unlimited value, including individual vector elements.
"""

import copy
import math
import re

from .tcp_configuration import definition

CONFIGURATION_OPERATIONS = {"configure_frames", "configure_settings", "restore_settings"}
CONTEXT = {
    "transaction.control_token": "",
    "transaction.server_instance": "",
    "transaction.frames_revision": -1,
    "transaction.settings_revision": -1,
    "transaction.deadline_unix": 0.0,
}
READ_ONLY = {"tcp.mount_frame", "frames.revision", "settings.revision"}
TOOL_FIELD = re.compile(r"tcp\.definitions\.([A-Za-z][A-Za-z0-9_-]{0,63})\.(pose|label|source)\Z")


def pose_vector(pose):
    return [float(v) for v in pose["position"] + pose["orientation"]]


def vector_pose(value):
    if not isinstance(value, list) or len(value) != 7:
        raise ValueError("Pose requires [x,y,z,qx,qy,qz,qw] in metres and xyzw")
    if any(type(v) not in (int, float) or not math.isfinite(v) for v in value):
        raise ValueError("Pose requires seven finite numbers")
    if abs(sum(v * v for v in value[3:]) - 1) > 2e-4:
        raise ValueError("Pose orientation must be a unit xyzw quaternion")
    return dict(position=value[:3], orientation=value[3:])


def encode_setting(value, field=None):
    if value is None and field and field.get("size"):
        return [0.0] * field["size"]
    if isinstance(value, (list, tuple)):
        return [0.0 if v is None else float(v) for v in value]
    if isinstance(value, bool):
        return value
    return 0.0 if value is None else float(value)


def decode_setting(value, field):
    if field.get("type") == "boolean":
        if type(value) is not bool:
            raise ValueError("Boolean parameter required")
        return value
    items = value if field.get("size") is not None else [value]
    if not isinstance(items, list) or any(type(v) not in (float, int) for v in items):
        raise ValueError("Numeric parameter required")
    if field.get("size") is not None and len(items) != field["size"]:
        raise ValueError("Wrong parameter vector length")
    if any(not math.isfinite(v) for v in items):
        raise ValueError("Parameters must be finite")
    if field.get("size") is not None:
        return [None if v == 0 and field.get("element_nullable") else v for v in items]
    return None if value == 0 and field.get("nullable") else value


def frame_parameters(*, tcp=None, tool=None, reference=None):
    result = {}
    if tcp is not None and tool is not None:
        raise ValueError("Specify either tcp or tool")
    if tcp is not None:
        if set(tcp) - {"active", "mount_frame", "definitions"}:
            raise ValueError("Unknown TCP field")
        if "active" in tcp:
            result["tcp.active"] = tcp["active"]
        if "mount_frame" in tcp:
            result["tcp.mount_frame"] = tcp["mount_frame"]
        if "definitions" in tcp:
            result["tcp.names"] = sorted(set(tcp["definitions"]) | {"flange"})
        for name, tool_definition in tcp.get("definitions", {}).items():
            tool_definition = definition(tool_definition)
            result[f"tcp.definitions.{name}.pose"] = pose_vector(tool_definition)
            for key in ("label", "source"):
                result[f"tcp.definitions.{name}.{key}"] = tool_definition.get(key, "")
    if tool is not None:
        result.update(frame_parameters(tcp=dict(active="custom", definitions={"custom": tool})))
    if reference is not None:
        result["reference.pose"] = pose_vector(reference)
    return result


class ConfigurationParameters:
    def __init__(self, controller):
        self.controller = controller

    def settings(self):
        method = getattr(self.controller, "settings", None)
        return method() if callable(method) else dict(values={}, fields={}, revision=0)

    def snapshot(self):
        frames = self.controller.frames()
        tcp = frames["tcp"]
        settings = self.settings()
        values = {
            "tcp.active": tcp["active"],
            "tcp.pose": pose_vector(frames["tool"]),
            "tcp.mount_frame": tcp["mount_frame"],
            "tcp.names": sorted(tcp["definitions"]),
            "reference.pose": pose_vector(frames["reference"]),
            "frames.revision": frames["revision"],
            "settings.revision": settings["revision"],
        }
        values.update(frame_parameters(tcp=dict(definitions=tcp["definitions"])))
        values.update({k: encode_setting(v) for k, v in settings["values"].items()})
        return values

    @staticmethod
    def owns(name):
        return (
            name in CONTEXT
            or name in READ_ONLY
            or name.startswith(
                (
                    "tcp.",
                    "reference.",
                    "motion.",
                    "motor.",
                    "integral.",
                    "settling_brake.",
                    "compensation.",
                    "mapping.",
                    "dynamics.",
                    "driver.",
                )
            )
        )

    def apply(self, updates, *, frames_revision=None, settings_revision=None):
        c = self.controller
        # Shared controllers enforce availability, stationarity and revision
        # inside their configuration methods under this same transaction lock.
        with c._lock:
            if getattr(c, "shared_commands", False) is not True:
                c.control_lease.require()
            frames = c.frames()
            settings = self.settings()
            tcp = copy.deepcopy(frames["tcp"])
            if frames_revision is not None and frames_revision != frames["revision"]:
                raise RuntimeError("Coordinate revision changed; read parameters again")
            if settings_revision is not None and settings_revision != settings["revision"]:
                raise RuntimeError("Settings revision changed; read parameters again")
            changes, coordinates = {}, {}
            active_pose = None
            names = None
            tcp_changed = False
            for name, value in updates.items():
                if name in READ_ONLY:
                    # Including an unchanged mount frame binds a portable TCP request.
                    if name != "tcp.mount_frame" or value != tcp["mount_frame"]:
                        raise ValueError(name + " is read-only or does not match this robot")
                elif name == "tcp.active":
                    tcp["active"] = value
                    tcp_changed = True
                elif name == "tcp.names":
                    if not isinstance(value, list) or not all(isinstance(v, str) for v in value):
                        raise ValueError("tcp.names requires a string array")
                    if "flange" not in value or len(set(value)) != len(value):
                        raise ValueError("tcp.names must contain flange and unique names")
                    names = value
                    tcp_changed = True
                elif name == "tcp.pose":
                    active_pose = vector_pose(value)
                    tcp_changed = True
                elif name == "reference.pose":
                    coordinates["reference"] = vector_pose(value)
                elif match := TOOL_FIELD.fullmatch(name):
                    tool_name, field = match.groups()
                    entry = tcp["definitions"].setdefault(tool_name, {})
                    if field == "pose":
                        entry.update(vector_pose(value))
                    elif not isinstance(value, str):
                        raise ValueError("TCP label/source must be strings")
                    else:
                        entry[field] = value
                    tcp_changed = True
                elif name in settings["fields"]:
                    changes[name] = decode_setting(value, settings["fields"][name])
                else:
                    raise ValueError("Unknown configuration parameter: " + name)
            if active_pose is not None:
                if any(TOOL_FIELD.fullmatch(k) for k in updates):
                    raise ValueError(
                        "Do not mix tcp.pose with named definitions in one transaction"
                    )
                name = tcp["active"]
                if name == "flange":
                    name = tcp["active"] = "custom"
                tcp["definitions"][name] = dict(**active_pose, source="operator_configuration")
            for key in updates:
                match = TOOL_FIELD.fullmatch(key)
                if (
                    match
                    and match[2] == "pose"
                    and f"tcp.definitions.{match[1]}.source" not in updates
                ):
                    tcp["definitions"][match[1]]["source"] = "operator_configuration"
            if tcp_changed:
                if names is not None:
                    if set(names) - tcp["definitions"].keys():
                        raise ValueError(
                            "Define new TCP poses in the same atomic request as tcp.names"
                        )
                    tcp["definitions"] = {n: tcp["definitions"][n] for n in names}
                coordinates["tcp"] = c.model.tcp_configuration.changed(tcp=tcp).snapshot()
            if not coordinates and not changes:
                return
            if coordinates:
                # Validate before changing any setting, including profile restores.
                c.validate_frames(**coordinates, revision=frames["revision"])
            if changes and coordinates:
                apply = getattr(c, "configure_settings_and_frames", None)
                if not callable(apply):
                    raise ValueError(
                        "This controller requires separate settings and coordinate transactions"
                    )
                apply(changes, coordinates, revision=settings["revision"])
            elif changes:
                c.configure_settings(changes, revision=settings["revision"])
            else:
                c.configure_frames(**coordinates, revision=frames["revision"])
