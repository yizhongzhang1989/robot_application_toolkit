"""Bind bounded marker evidence to one live, explicitly configured capture source.

This gate owns no robot client. A passed image check is one precondition of the
existing marker experiment, never a motion or physical centering authorization.
"""

import hashlib
import math
import time
from pathlib import Path

import cv2
import numpy as np

from .marker_identity import assess_marker_identity, validate_marker_identity_reference

MAXIMUM_FRAME_AGE_S = 1.5


class MarkerIdentityRuntime:
    def __init__(self, calibration, inputs, marker_id):
        self.calibration, self.inputs = calibration, inputs
        self.previous_frame = None
        validate_marker_identity_reference(
            calibration,
            inputs["intrinsics"],
            inputs["reference"],
            camera_id=inputs["source"]["image_topic"],
            marker_id=marker_id,
        )

    def check(self, sample, directory, camera):
        result = {
            "sample_id": sample.get("id"),
            "status": "rejected",
            "source": self.inputs["source"],
            "reference_file_sha256": self.inputs["reference_file_sha256"],
            "intrinsics_file_sha256": self.inputs["intrinsics_file_sha256"],
            "maximum_frame_age_s": MAXIMUM_FRAME_AGE_S,
            "frame_freshness_verified": False,
            "native_target_corners_observed": False,
            "physical_marker_centering_verified": False,
            "motion_authorized": False,
            "timestamp_scope": "camera-node host receipt; exposure time unavailable",
            "source_scope": "configured ROS topics and consumer; not physical camera authentication",
        }
        try:
            row = sample["cameras"]["fixed"]
            actual_source = {
                "image_topic": getattr(camera, "topic", None),
                "health_topic": getattr(camera, "health_topic", None),
                "mode": getattr(camera, "mode", None),
            }
            if row.get("source") != self.inputs["source"] or actual_source != row["source"]:
                raise ValueError("fixed camera source differs from the frozen plan")
            received = row["received_monotonic"]
            received_unix = row["received_at_unix"]
            frame_key = (row["connection_id"], row["sequence"], received)
            if (
                type(frame_key[0]) is not int
                or type(frame_key[1]) is not int
                or frame_key[0] < 1
                or frame_key[1] < 1
                or self.previous_frame is not None
                and (
                    frame_key[0] != self.previous_frame[0]
                    or frame_key[1] <= self.previous_frame[1]
                    or received <= self.previous_frame[2]
                )
            ):
                raise ValueError("fixed camera frame repeated or connection changed")

            def check_age():
                ages = [time.monotonic() - received, time.time() - received_unix]
                if not all(math.isfinite(age) and 0 <= age <= MAXIMUM_FRAME_AGE_S for age in ages):
                    raise ValueError("fixed camera frame stale or timestamp invalid")
                return {"monotonic_s": ages[0], "unix_s": ages[1]}

            result["frame_age_before"] = check_age()
            directory = Path(directory).resolve()
            path = (directory / row["image"]).resolve()
            if path.parent != directory or path.suffix.lower() != ".png":
                raise ValueError("identity requires an original PNG in this capture directory")
            encoded = path.read_bytes()
            result["image_sha256"] = hashlib.sha256(encoded).hexdigest()
            if result["image_sha256"] != row["sha256"]:
                raise ValueError("captured original image hash changed")
            image = cv2.imdecode(np.frombuffer(encoded, dtype=np.uint8), cv2.IMREAD_UNCHANGED)
            if image is None:
                raise ValueError("captured original image cannot be decoded")
            assessment = assess_marker_identity(
                self.calibration,
                image,
                self.inputs["intrinsics"],
                self.inputs["reference"],
                camera_id=self.inputs["source"]["image_topic"],
            )
            result["image_assessment"] = assessment
            result["frame_age_after"] = check_age()
            result["frame_freshness_verified"] = True
            if not assessment["identity_evidence_accepted"]:
                raise ValueError(
                    "selected marker identity rejected: "
                    + ", ".join(assessment["rejection_reasons"])
                )
            result.update(
                status=assessment["status"],
                native_target_corners_observed=assessment["native_target_corners_observed"],
                frame={
                    "connection_id": frame_key[0],
                    "sequence": frame_key[1],
                    "received_monotonic": received,
                    "received_at_unix": received_unix,
                },
            )
            self.previous_frame = frame_key
        except (ValueError, KeyError, TypeError, OSError) as exc:
            result["rejection_reason"] = str(exc)
        return result
