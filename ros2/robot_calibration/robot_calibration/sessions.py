"""Persistent calibration observations and native reports; no robot commands."""

import copy
import hashlib
import json
import time
import uuid
from collections import Counter
from pathlib import Path

from robot_calibration.capture import ID, CaptureSessions, atomic_json, safe_child


class RobotNotStationary(ValueError):
    """An uncommitted observation was rejected because measured motion continued."""


class WindowedFeedback(dict):
    """A measured packet checked by a local device-specific stationarity window.

    Keep the decision on the Python object, never trust a flag from ROS or JSON.
    Raw positions and velocities are retained for the acquisition record.
    """

    def __init__(self, state, window):
        super().__init__(state)
        self.stationary_error = None
        try:
            window.require_stationary(state)
        except (ValueError, RuntimeError, TypeError) as exc:
            self.stationary_error = str(exc) or "stationary feedback required"


def calibration_readiness(snapshot):
    """Describe acquisition diagnostics; the solver re-detects every saved image."""
    samples = snapshot["samples"]
    usable = [sample for sample in samples if sample.get("calibration_usable", True)]
    fit = sum(sample["split"] == "fit" for sample in usable)
    validation = sum(sample["split"] == "validation" for sample in usable)
    return dict(
        collected=len(samples),
        usable_fit=fit,
        usable_validation=validation,
        excluded=len(samples) - len(usable),
        rejection_counts=dict(
            Counter(
                sample.get("rejection_reason") or "unknown"
                for sample in samples
                if not sample.get("calibration_usable", True)
            )
        ),
        policy="scara_split" if snapshot.get("scara") else "all_captured_images",
        ready=bool(samples),
    )


def capture_authority(state):
    """Identity fence for passive reads, never a substitute for a command lease."""
    lease = state.get("control_lease")
    if isinstance(lease, dict) and type(lease.get("active")) is bool:
        return ("lease", lease.get("active"), lease.get("owner"))
    if (
        "control_lease" in state
        or state.get("control_framework") != "ros2_control"
        or state.get("joint_names") != ["joint1", "joint2", "joint3", "joint4"]
        or not state.get("instance_id")
        or type(state.get("command_generation")) is not int
        or not state.get("flange_pose")
        or state.get("device_mode", "idle") not in {"idle", "disabled"}
        # RunQueuedCmd is an executor flag, not a motion or queue-depth indicator.
        or any((state.get(k) or {}).get("active") for k in ("operation", "action"))
        or any(
            state.get(k)
            for k in (
                "motion",
                "jog",
                "running",
                "drag",
                "streaming",
                "paused",
                "recovery_required",
                "stop_unconfirmed",
                "feedback_frozen",
            )
        )
        or (state.get("ros2_control") or {}).get("stopping")
    ):
        raise ValueError("Missing lease or stationary M1 feedback identity")
    return (
        "shared",
        state["instance_id"],
        state["command_generation"],
        state.get("feedback_generation"),
        state.get("takeover_generation"),
    )


def validate_capture_state(state, mode):
    """Validate passive sampling, without requiring or restoring motion ownership."""
    import numpy as np

    prefix = "fresh stationary robot feedback required: "
    backend = "sim" if state.get("backend") == "simulation" else state.get("backend")
    if backend != mode or not state.get("connected") or state.get("errors"):
        raise ValueError(prefix + "robot disconnected, faulted or in a different backend")
    age = state.get("feedback_age", float("inf"))
    if not isinstance(age, (int, float)) or not 0 <= age < 0.2:
        raise ValueError(prefix + f"feedback age {age!r} s must be below 0.2 s")
    physical = state.get("physical_teach") or {}
    freedrive = state.get("freedrive") or {}
    if physical.get("active") or freedrive.get("active"):
        raise ValueError(prefix + "finish physical teaching / freedrive before capture")
    released = (
        state.get("mode") == "physical_teach_released"
        and physical.get("active") is False
        and physical.get("pending") is True
        and state.get("command_ready") is False
    )
    if state.get("mode") not in {"idle", "disabled"} and not released:
        raise ValueError(prefix + f"robot mode is {state.get('mode')!r}")
    velocity = state.get("velocities")
    if not velocity or not np.isfinite(velocity).all():
        raise ValueError(prefix + "measured joint velocities are unavailable")
    if "control_lease" not in state and state.get("control_framework") == "ros2_control":
        capture_authority(state)
        if mode == "hardware" and isinstance(state, WindowedFeedback):
            if state.stationary_error:
                raise RobotNotStationary(state.stationary_error)
            return
        if len(velocity) != 4 or abs(velocity[2]) > 0.003:
            raise RobotNotStationary(prefix + "SCARA vertical speed exceeds 0.003 m/s")
    peak = max(abs(v) for v in velocity)
    if peak > 0.02:
        raise RobotNotStationary(prefix + f"joint speed {peak:.4f} rad/s exceeds 0.02 rad/s")


class CalibrationSessions(CaptureSessions):
    """Immutable session configuration, append-only views, explicit fit/validation split."""

    def __init__(self, root, toolkit_root, mode):
        super().__init__(root, mode)
        self.toolkit_root = Path(toolkit_root).resolve()

    def create(
        self,
        *,
        robot_id,
        camera_id,
        pattern,
        calibration_mode,
        frames,
        name="",
        board_frame="board",
        setup_id="setup",
        scara=None,
        intrinsics_source=None,
    ):
        from robot_calibration import CameraCalibration

        from .scara import scara_parameters

        scara = scara_parameters(calibration_mode, scara)
        if calibration_mode not in {"intrinsic", "eye_in_hand", "scara_eye_in_hand", "eye_to_hand"}:
            raise ValueError("unsupported calibration mode")
        if not all(
            isinstance(v, str) and ID.fullmatch(v) for v in (camera_id, board_frame, setup_id)
        ):
            raise ValueError("select a declared robot and camera")
        if calibration_mode != "intrinsic" and (
            not isinstance(robot_id, str) or not ID.fullmatch(robot_id)
        ):
            raise ValueError("hand-eye calibration requires a declared robot")
        if calibration_mode == "intrinsic":
            robot_id, frames = None, None
        if not isinstance(name, str) or len(name) > 120:
            raise ValueError("session name is too long")
        workflow = CameraCalibration.validated_pattern(self.toolkit_root, pattern)
        identity = time.strftime("%Y%m%d_%H%M%S") + "_" + uuid.uuid4().hex[:12]
        value = dict(
            schema_version=1,
            id=identity,
            name=name or identity,
            created_unix=time.time(),
            acquisition_mode=self.mode,
            robot_id=robot_id,
            camera_id=camera_id,
            calibration_mode=calibration_mode,
            scara=scara,
            intrinsics_source=copy.deepcopy(intrinsics_source),
            board_frame=board_frame,
            setup_id=setup_id,
            pattern=workflow.pattern_config,
            pattern_sha256=workflow.pattern_sha256,
            pattern_source=workflow.pattern_source(),
            frames=copy.deepcopy(frames),
            samples=[],
            sample_count=0,
            solutions=[],
            events=[],
        )
        with self.lock:
            directory = self.directory(identity)
            directory.mkdir(parents=True, exist_ok=False)
            # Export the effective toolkit definition, not a reference to the site's default.
            atomic_json(directory / "pattern.json", value["pattern"])
            atomic_json(directory / "session.json", value)
        return value

    def append(
        self,
        identity,
        *,
        image,
        before,
        after,
        observation,
        timestamp,
        split,
        source=None,
        rejection_reason=None,
    ):
        """Persist an actually observed static pose; never count repeated image bytes twice."""
        import cv2
        import numpy as np

        from .geometry import pose_distance, pose_matrix

        if split not in {"fit", "validation"}:
            raise ValueError("select fit or validation before capture")
        if rejection_reason not in {
            None,
            "board_not_visible",
            "insufficient_board_corners",
            "board_motion",
        }:
            raise ValueError("unsupported observation rejection reason")
        if rejection_reason is None and (
            not observation.get("found") or observation.get("count", 0) < 16
        ):
            raise ValueError("need at least 16 detected board corners")
        if not np.isfinite(timestamp) or not 0 <= time.time() - timestamp <= 1:
            raise ValueError("image is stale or has an invalid source timestamp")
        value = self.read(identity)
        handeye = value["calibration_mode"] != "intrinsic"
        if value.get("scara") and list(image.shape[1::-1]) != value["scara"]["image_size"]:
            raise ValueError("SCARA 采图分辨率与当前会话固定内参不一致")
        if handeye:
            for state in (before, after):
                validate_capture_state(state, self.mode)
            if (before.get("physical_teach") or {}).get("generation") != (
                after.get("physical_teach") or {}
            ).get("generation"):
                raise ValueError("physical teaching state changed during capture")
            if value.get("scara") and capture_authority(before) != capture_authority(after):
                raise ValueError(
                    "control ownership or controller generation changed during capture"
                )
            delta, angle = pose_distance(before["tcp_pose"], after["tcp_pose"])
            if delta > 0.0003 or angle > 0.003:
                raise RobotNotStationary("robot moved during capture")
        ok, encoded = cv2.imencode(".png", image)
        if not ok:
            raise OSError("image encoding failed")
        digest = hashlib.sha256(encoded.tobytes()).hexdigest()
        with self.lock:
            value = self.read(identity)
            if handeye and any(state["frames"] != value["frames"] for state in (before, after)):
                raise ValueError("robot coordinate configuration changed")
            if observation.get("pattern_sha256") != value["pattern_sha256"]:
                raise ValueError("board configuration changed")
            if any(s["image_sha256"] == digest for s in value["samples"]):
                raise ValueError("duplicate image is not an independent calibration view")
            if value["calibration_mode"] != "intrinsic":
                for sample in value["samples"]:
                    distance, rotation = pose_distance(
                        sample["after"]["tcp_pose"], after["tcp_pose"]
                    )
                    if distance < 0.002 and rotation < 0.01:
                        raise ValueError(
                            "move to a distinct pose before another hand-eye observation"
                        )
            sample_id = "view_" + uuid.uuid4().hex[:12]
            sample = dict(
                id=sample_id,
                split=split,
                image=sample_id + ".png",
                image_sha256=digest,
                image_size=[int(image.shape[1]), int(image.shape[0])],
                timestamp=timestamp,
                timestamp_scope="host image receipt; not a synchronized exposure timestamp",
                observation=copy.deepcopy(observation),
                before=copy.deepcopy(before),
                after=copy.deepcopy(after),
                end_to_base=pose_matrix(after["tcp_pose"]).tolist() if handeye else None,
                source=source,
                calibration_usable=rejection_reason is None,
                rejection_reason=rejection_reason,
            )
            # A crash can leave an orphan PNG, never a successful entry with no image.
            (self.directory(identity) / sample["image"]).write_bytes(encoded.tobytes())
            value["samples"].append(sample)
            value["sample_count"] = len(value["samples"])
            atomic_json(self.directory(identity) / "session.json", value)
            return sample

    def solve(self, identity):
        from robot_calibration import CalibrationView, CameraCalibration

        snapshot = self.read(identity)
        samples = snapshot["samples"]
        if not samples:
            raise ValueError("no captured images to calibrate")
        directory = self.directory(identity)
        for sample in samples:
            path = safe_child(directory, sample["image"])
            if hashlib.sha256(path.read_bytes()).hexdigest() != sample["image_sha256"]:
                raise ValueError("recorded image changed after capture")
        workflow = CameraCalibration(self.toolkit_root, snapshot["pattern"])
        solution_id = "solution_" + uuid.uuid4().hex[:12]
        output = directory / solution_id
        self.event(identity, "solve_started", {"id": solution_id, "samples": len(samples)})
        try:
            result = workflow.run(
                [
                    CalibrationView(s["id"], directory / s["image"], s["split"], s["end_to_base"])
                    for s in samples
                ],
                output,
                mode=snapshot["calibration_mode"],
                minimum_fit_views=None,
                use_all_views=not snapshot.get("scara")
                or not any(s["split"] == "validation" for s in samples),
                **({"scara": snapshot["scara"]} if snapshot.get("scara") else {}),
            )
        except Exception as exc:
            self.event(identity, "solve_failed", {"id": solution_id, "error": str(exc)})
            raise
        # The workflow writes JSON with converted NumPy values and original report links.
        result = json.loads((output / "workflow.json").read_text())
        result["acquisition_summary"] = {
            "captured": len(snapshot["samples"]),
            "submitted": len(samples),
            "usable": len(result["detected_fit_ids"]),
            "excluded": [
                {"id": s["id"], "split": s["split"], "reason": "board_not_detected_by_solver"}
                for s in samples
                if s["id"] not in result["detected_fit_ids"]
                and s["id"] not in result.get("validation_ids", [])
            ],
            "capture_warnings": [
                {"id": s["id"], "split": s["split"], "reason": s.get("rejection_reason")}
                for s in samples
                if not s.get("calibration_usable", True)
            ],
        }
        atomic_json(output / "workflow.json", result)
        with self.lock:
            value = self.read(identity)
            value["solutions"].append(
                {"id": solution_id, "status": result["status"], "accepted": False}
            )
            atomic_json(directory / "session.json", value)
        return {"id": solution_id, **result}

    def solution(self, identity, solution_id=None):
        value = self.read(identity)
        if not value["solutions"]:
            return None
        solution_id = solution_id or value["solutions"][-1]["id"]
        if solution_id not in {s["id"] for s in value["solutions"]}:
            raise ValueError("unknown calibration solution")
        result = json.loads(
            (safe_child(self.directory(identity), solution_id) / "workflow.json").read_text()
        )
        return {"id": solution_id, **result}

    def replay_plan(self, identity, state, *, workspace_min, workspace_max, sample_ids=None):
        """Freeze measured Cartesian targets and starting state for explicit review."""
        import numpy as np

        snapshot = self.read(identity)
        if snapshot["calibration_mode"] == "intrinsic":
            raise ValueError(
                "fixed-camera intrinsic sessions use manual board movement, not robot replay"
            )
        bounds = np.asarray([workspace_min, workspace_max], dtype=float)
        if (
            bounds.shape != (2, 3)
            or not np.isfinite(bounds).all()
            or np.any(bounds[0] >= bounds[1])
        ):
            raise ValueError("provide finite workspace bounds in metres")
        if state["frames"] != snapshot["frames"] or state["mode"] != "idle":
            raise ValueError("replay requires unchanged frames and an idle robot")
        samples = snapshot["samples"]
        if sample_ids is not None:
            if not isinstance(sample_ids, list) or len(set(sample_ids)) != len(sample_ids):
                raise ValueError("sample selection must contain distinct identities")
            by_id = {s["id"]: s for s in samples}
            if any(key not in by_id for key in sample_ids):
                raise ValueError("unknown recorded pose")
            samples = [by_id[key] for key in sample_ids]
        if not samples:
            raise ValueError("no recorded poses to replay")
        for pose in [state["tcp_pose"], *(s["after"]["tcp_pose"] for s in samples)]:
            if np.any(np.asarray(pose["position"]) < bounds[0]) or np.any(
                np.asarray(pose["position"]) > bounds[1]
            ):
                raise ValueError("recorded pose or starting pose outside workspace")
        return dict(
            id="replay_" + uuid.uuid4().hex[:12],
            source_session=identity,
            start=copy.deepcopy(state["tcp_pose"]),
            frames=snapshot["frames"],
            workspace_min=bounds[0].tolist(),
            workspace_max=bounds[1].tolist(),
            speed_m_s=0.01,
            angular_speed_rad_s=0.08,
            waypoints=[
                dict(id=s["id"], pose=s["after"]["tcp_pose"], split=s["split"]) for s in samples
            ],
            trajectory_scope="TCP segments in configured bounds; collision clearance requires operator confirmation",
        )
