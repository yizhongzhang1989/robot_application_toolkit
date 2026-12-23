"""Raw stationary scan observations and provenance, without a calibration board."""

import copy
import hashlib
import time
import uuid

import cv2
import numpy as np

from robot_calibration.capture import ID, CaptureSessions, atomic_json
from robot_calibration.geometry import pose_distance
from robot_calibration.sessions import (
    RobotNotStationary,
    capture_authority,
    validate_capture_state,
)


class ScanSessions(CaptureSessions):
    def create(self, *, robot_id, camera_id, frames, name="", intrinsics=None, calibration=None):
        if not all(isinstance(v, str) and ID.fullmatch(v) for v in (robot_id, camera_id)):
            raise ValueError("a declared robot and camera are required")
        if not isinstance(name, str) or len(name) > 120 or not isinstance(frames, dict):
            raise ValueError("bounded session name and measured robot frames required")
        identity = time.strftime("%Y%m%d_%H%M%S") + "_" + uuid.uuid4().hex[:12]
        value = dict(
            schema_version=1,
            kind="reconstruction",
            id=identity,
            name=name or identity,
            created_unix=time.time(),
            acquisition_mode=self.mode,
            robot_id=robot_id,
            camera_id=camera_id,
            frames=copy.deepcopy(frames),
            intrinsics=copy.deepcopy(intrinsics),
            calibration=copy.deepcopy(calibration),
            samples=[],
            sample_count=0,
            events=[],
        )
        with self.lock:
            directory = self.directory(identity)
            directory.mkdir(parents=True, exist_ok=False)
            atomic_json(directory / "session.json", value)
        return value

    def append(self, identity, *, frame, before, after, split, source=None):
        if split not in {"fit", "validation"}:
            raise ValueError("declare the view split before capture")
        if (
            not np.isfinite(frame.received_at_unix)
            or not 0 <= time.time() - frame.received_at_unix <= 1
        ):
            raise ValueError("image is stale or has an invalid timestamp")
        for state in (before, after):
            validate_capture_state(state, self.mode)
        for key in ("frames", "joint_names"):
            if before[key] != after[key]:
                raise ValueError("robot frames or joint identity changed")
        if (before.get("physical_teach") or {}).get("generation") != (
            after.get("physical_teach") or {}
        ).get("generation"):
            raise ValueError("physical teaching changed during capture")
        if capture_authority(before) != capture_authority(after):
            raise ValueError("control ownership changed during capture")
        distance, angle = pose_distance(before["tcp_pose"], after["tcp_pose"])
        if distance > 0.0003 or angle > 0.003:
            raise RobotNotStationary("robot moved during capture")
        ok, encoded = cv2.imencode(".png", frame.image)
        if not ok:
            raise OSError("image encoding failed")
        data = encoded.tobytes()
        digest = hashlib.sha256(data).hexdigest()
        with self.lock:
            value = self.read(identity)
            if after["frames"] != value["frames"]:
                raise ValueError("robot coordinate configuration changed")
            if any(s["image_sha256"] == digest for s in value["samples"]):
                raise ValueError("duplicate image is not an independent scan observation")
            for other in value["samples"]:
                d, a = pose_distance(other["after"]["tcp_pose"], after["tcp_pose"])
                if d < 0.002 and a < 0.01:
                    raise ValueError("move to a distinct pose before another scan observation")
            sid = "view_" + uuid.uuid4().hex[:12]
            sample = dict(
                id=sid,
                image=sid + ".png",
                image_sha256=digest,
                split=split,
                image_size=[int(frame.image.shape[1]), int(frame.image.shape[0])],
                timestamp=frame.received_at_unix,
                received_monotonic=frame.received_monotonic,
                sequence=frame.sequence,
                connection_id=frame.connection_id,
                timestamp_scope="host image receipt; not a synchronized exposure timestamp",
                before=copy.deepcopy(before),
                after=copy.deepcopy(after),
                source=copy.deepcopy(source),
            )
            (self.directory(identity) / sample["image"]).write_bytes(data)
            value["samples"].append(sample)
            value["sample_count"] = len(value["samples"])
            atomic_json(self.directory(identity) / "session.json", value)
            return sample
