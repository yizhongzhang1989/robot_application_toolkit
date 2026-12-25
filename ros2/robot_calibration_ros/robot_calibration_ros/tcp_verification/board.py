"""Calibrated coded-board observations in the selected robot base frame."""

import math

import cv2
import numpy as np
from industry_cv import estimate_board_pose
from industry_cv.geometry.rigid import rigid_transform
from robot_calibration import CameraCalibration

MAX_BOARD_SHIFT_M = 0.0005


class BoardObservationUnstable(ValueError):
    """A capture batch has not settled; distinct from a stable changed board."""


class Board:
    def __init__(self, toolkit, bundle, camera_id, robot_id):
        camera = bundle["cameras"][camera_id]
        extrinsics = camera["extrinsics"]
        if extrinsics["mount"] != "base" or extrinsics["robot_id"] != robot_id:
            raise ValueError("Require a fixed camera in this robot base")
        board = bundle["boards"][extrinsics["board_frame"]]
        if board["robot_id"] != robot_id or board["pattern"]["pattern_id"] not in {
            "grid_board",
            "charuco_board",
        }:
            raise ValueError("A matching board with unambiguous native corner IDs is required")
        self.workflow = CameraCalibration(toolkit, board["pattern"])
        if self.workflow.pattern_sha256 != board["pattern_sha256"]:
            raise ValueError("Pattern changed since calibration")
        self.lens = camera["intrinsics"]
        self.mount = rigid_transform(extrinsics["camera_to_base"])
        self.objects = np.array(
            [p["board_point_m"] for p in self.workflow.ordered_corners()["corners"]]
        )

    def observe(self, image):
        if list(image.shape[1::-1]) != self.lens["image_size"]:
            raise ValueError("Camera resolution differs from calibration")
        return self._fit(self.workflow.observe(image))

    def _fit(self, obs):
        if not obs["found"] or obs["count"] < 16:
            raise ValueError("Insufficient identified corners to check the board")
        ids = obs["corner_indices"]
        if len(set(ids)) != len(ids) or min(ids) < 0 or max(ids) >= len(self.objects):
            raise ValueError("Invalid native corner identities")
        objects = self.objects[ids]
        if not np.allclose(objects, obs["object_points_m"], rtol=0, atol=1e-8):
            raise ValueError("Native corner coordinates changed")
        if cv2.contourArea(cv2.convexHull(objects[:, :2].astype(np.float32))) < 0.0016:
            raise ValueError("Detected corners cover too little of the board")
        pose = estimate_board_pose(
            obs, self.lens["camera_matrix"], self.lens["distortion_coefficients"]
        )
        if not (pose["reprojection_rms_px"] <= 0.65 and max(pose["point_errors_px"]) <= 1.5):
            raise ValueError("Board reprojection residual exceeds limit")
        transform = self.mount @ rigid_transform(pose["board_to_camera"])
        xyz = self.objects @ transform[:3, :3].T + transform[:3, 3]
        return dict(observation=obs, pose=pose, board_to_base=transform.tolist(), xyz=xyz.tolist())

    def check_visible(self, reference, observation):
        """Remove the effect of comparing different PnP supports during occlusion."""
        old, new = reference["observation"], observation["observation"]
        if old["corner_indices"] == new["corner_indices"]:
            return self.check(reference, observation)
        common = sorted(set(old["corner_indices"]).intersection(new["corner_indices"]))
        if len(common) < 16:
            raise ValueError("Insufficient shared native corners to verify board stability")

        def matched(obs):
            rows = {idx: i for i, idx in enumerate(obs["corner_indices"])}
            subset = dict(obs, count=len(common), corner_indices=common)
            for key in ("object_points_m", "image_points"):
                subset[key] = [obs[key][rows[idx]] for idx in common]
            return self._fit(subset)

        # Keep the original full-board targets. Only the change estimate
        # uses identical visible IDs in the two images; check every board point.
        before, after = matched(old), matched(new)
        return self.check(before, after)

    def check(self, reference, observation):
        # Compare the whole plane, not just the center. A tool may obscure a
        # corner, but the visible board must still constrain its position.
        current, saved = np.asarray(observation["xyz"]), np.asarray(reference["xyz"])
        if current.shape != saved.shape or current.shape != self.objects.shape:
            raise ValueError("Incomplete board geometry")
        errors = np.linalg.norm(current - saved, axis=1)
        if not np.isfinite(errors).all() or errors.max() > MAX_BOARD_SHIFT_M:
            raise ValueError(
                "标定板移动或位姿估计不稳定（Board moved or pose uncertain）："
                f"最大偏差 {errors.max() * 1000:.3f} mm，允许 {MAX_BOARD_SHIFT_M * 1000:.3f} mm；"
                f"最大偏差角点 ID={int(np.argmax(errors))}"
            )
        return float(errors.max())

    def verify_geometry(self, view):
        ref = view["reference"]
        transform = self.mount @ rigid_transform(ref["pose"]["board_to_camera"])
        xyz = self.objects @ transform[:3, :3].T + transform[:3, 3]
        tilt = math.degrees(math.acos(min(1, abs(transform[2, 2]))))
        if (
            view["pattern_sha256"] != self.workflow.pattern_sha256
            or not math.isclose(tilt, view["tilt_deg"], abs_tol=1e-8)
            or not np.allclose(transform, ref["board_to_base"], atol=1e-10, rtol=0)
            or not np.allclose(xyz, ref["xyz"], atol=1e-10, rtol=0)
            or any(
                t["board_point_m"] != self.objects[t["index"]].tolist()
                or t["point_m"] != ref["xyz"][t["index"]]
                for t in view["targets"]
            )
        ):
            raise ValueError("Corner does not agree with frozen geometry")

    def check_reviewed(self, reference, observed):
        """Reobserve every reviewed target; extra detections never extend the route."""
        self.verify_geometry(reference)
        self.verify_geometry(observed)
        wanted = [t["index"] for t in reference["targets"]]
        seen = [t["index"] for t in observed["targets"]]
        if not wanted or len(set(wanted)) != len(wanted) or len(set(seen)) != len(seen):
            raise ValueError("Missing or repeated reviewed corner identity")
        missing = sorted(set(wanted) - set(seen))
        if missing:
            raise ValueError(f"已确认的特征点在执行前复核中缺失：{missing}，请重新预览")
        return self.check(reference["reference"], observed["reference"])

    def freeze(self, frames):
        readings = [self.observe(frame.image) for frame in frames]
        if (
            len({frame.sequence for frame in frames}) < 3
            or len({frame.connection_id for frame in frames}) != 1
        ):
            raise ValueError("Need three independent frames on the same connection")
        best = max(
            range(len(readings)),
            key=lambda i: (
                readings[i]["observation"]["count"],
                -readings[i]["pose"]["reprojection_rms_px"],
            ),
        )
        ref = readings[best]
        try:
            scatter = max(self.check(ref, item) for item in readings)
        except ValueError as exc:
            raise BoardObservationUnstable(str(exc)) from exc
        seen = {}
        for frame, item in zip(frames, readings, strict=True):
            obs = item["observation"]
            for i, px in zip(obs["corner_indices"], obs["image_points"], strict=True):
                seen.setdefault(i, []).append(dict(sequence=frame.sequence, pixel=px))
        targets = []
        for i in sorted(seen):
            targets.append(
                dict(
                    index=i,
                    board_point_m=self.objects[i].tolist(),
                    point_m=ref["xyz"][i],
                    observations=seen[i],
                )
            )
        tilt = math.degrees(math.acos(min(1, abs(ref["board_to_base"][2][2]))))
        return dict(
            reference=ref,
            reference_sequence=frames[best].sequence,
            targets=targets,
            pattern_sha256=self.workflow.pattern_sha256,
            tilt_deg=tilt,
            max_scatter_m=scatter,
            frames=[
                dict(
                    sequence=f.sequence,
                    received_unix=f.received_at_unix,
                    ids=v["observation"]["corner_indices"],
                    rms_px=v["pose"]["reprojection_rms_px"],
                )
                for f, v in zip(frames, readings, strict=True)
            ],
        )
