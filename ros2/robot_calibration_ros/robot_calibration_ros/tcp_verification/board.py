"""Native coded or ordered board observations in the selected robot base frame."""

import math

import cv2
import numpy as np
from industry_cv import estimate_board_pose
from industry_cv.geometry.rigid import rigid_transform
from robot_calibration import CameraCalibration
from robot_calibration.pattern_contract import planar_points

MAX_BOARD_SHIFT_M = 0.0005


class BoardObservationUnstable(ValueError):
    """A capture batch has not settled; distinct from a stable changed board."""


class Board:
    def __init__(self, toolkit, bundle, camera_id, robot_id, *, pattern=None):
        camera = bundle["cameras"][camera_id]
        extrinsics = camera["extrinsics"]
        if extrinsics["mount"] != "base" or extrinsics["robot_id"] != robot_id:
            raise ValueError("Require a fixed camera in this robot base")
        if pattern is None:
            board = bundle["boards"][extrinsics["board_frame"]]
            if board["robot_id"] != robot_id:
                raise ValueError("标定板与所选机器人不匹配")
            self.workflow = CameraCalibration(toolkit, board["pattern"])
            if self.workflow.pattern_sha256 != board["pattern_sha256"]:
                raise ValueError("Pattern changed since calibration")
        else:
            self.workflow = CameraCalibration.validated_pattern(toolkit, pattern)
        self.source = self.workflow.pattern_source()
        self.selection = "camera_calibration" if pattern is None else "verification_selection"
        self.lens = camera["intrinsics"]
        self.mount = rigid_transform(extrinsics["camera_to_base"])
        self.objects = planar_points(self.workflow.pattern)

    def observe(self, image):
        if list(image.shape[1::-1]) != self.lens["image_size"]:
            raise ValueError("Camera resolution differs from calibration")
        if self.workflow.pattern_source() != self.source:
            raise ValueError("标定板工具库实现或参数定义已改变，请重启空闲节点并重新预览")
        return self._fit(self.workflow.observe(image, include_correspondence=True))

    def _fit(self, obs):
        if not obs["found"]:
            name = self.workflow.pattern_config.get(
                "name", self.workflow.pattern_config["pattern_id"]
            )
            raise ValueError(
                f"camera_calibration_toolkit 原生检测未检出 {name} 特征点"
                f"（所选板完整几何为 {len(self.objects)} 点）。请核对板参数、"
                "完整可见范围、遮挡、清晰度和光照；点阵数量的含义以工具库参数说明为准。"
            )
        # Complete native boards can be smaller than the historical 16-point
        # partial-view requirement; PnP still requires at least four planar points.
        required = min(16, len(self.objects))
        if obs["count"] < required:
            raise ValueError(
                f"原生检测只有 {obs['count']} 个特征点，本板位姿复核需要至少 {required} 个"
            )
        ids = obs["corner_indices"]
        if len(set(ids)) != len(ids) or min(ids) < 0 or max(ids) >= len(self.objects):
            raise ValueError("Invalid native corner identities")
        identity = obs.get("native_identity", {})
        keys = identity.get("point_keys", [])
        if (
            identity.get("source") != "camera_calibration_toolkit.detect_corners"
            or len(keys) != len(ids)
            or len({tuple(key) for key in keys}) != len(keys)
        ):
            raise ValueError("检测记录缺少原生特征点对应关系")
        if identity.get("kind") == "native_order" and (
            identity.get("ids") is not None
            or ids != list(range(len(self.objects)))
            or keys != [[i, 0] for i in ids]
        ):
            raise ValueError("原生有序标定板需要完整点序；不能使用缺失、重排或猜测补齐的点")
        objects = self.objects[ids]
        if not np.allclose(objects, obs["object_points_m"], rtol=0, atol=1e-8):
            raise ValueError("Native corner coordinates changed")
        if (
            len(ids) < len(self.objects)
            and cv2.contourArea(cv2.convexHull(objects[:, :2].astype(np.float32))) < 0.0016
        ):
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
        if len(common) < min(16, len(self.objects)):
            raise ValueError("Insufficient shared native corners to verify board stability")

        def matched(obs):
            rows = {idx: i for i, idx in enumerate(obs["corner_indices"])}
            subset = dict(obs, count=len(common), corner_indices=common)
            for key in ("object_points_m", "image_points"):
                subset[key] = [obs[key][rows[idx]] for idx in common]
            subset["native_identity"] = dict(
                obs["native_identity"],
                point_keys=[obs["native_identity"]["point_keys"][rows[idx]] for idx in common],
            )
            return self._fit(subset)

        # Keep the original full-board targets. Only the change estimate
        # uses identical visible IDs in the two images; check every board point.
        before, after = matched(old), matched(new)
        return self.check(before, after)

    def check(self, reference, observation):
        if "observation" in reference:
            old, new = reference["observation"], observation["observation"]
            if old.get("native_identity", {}).get("kind", "native_ids") != new.get(
                "native_identity", {}
            ).get("kind", "native_ids"):
                raise ValueError("跨帧原生对应方式改变，请重新预览")
            mappings = []
            for obs in (old, new):
                keys = obs.get("native_identity", {}).get("point_keys", [])
                if len(keys) != len(obs["corner_indices"]):
                    raise ValueError("跨帧复核缺少原生特征身份，请重新识别")
                mappings.append(dict(zip(obs["corner_indices"], keys, strict=True)))
            if any(
                mappings[0][i] != mappings[1][i] for i in mappings[0].keys() & mappings[1].keys()
            ):
                raise ValueError("同一板面点的原生编号在不同帧中改变，身份复核失败")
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
            or ("pattern" in view and view["pattern"] != self.workflow.pattern_config)
            or ("pattern_source" in view and view["pattern_source"] != self.source)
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
        seen, native_keys = {}, {}
        for frame, item in zip(frames, readings, strict=True):
            obs = item["observation"]
            for i, px, key in zip(
                obs["corner_indices"],
                obs["image_points"],
                obs["native_identity"]["point_keys"],
                strict=True,
            ):
                if i in native_keys and native_keys[i] != key:
                    raise ValueError("不同帧的局部可见点原生编号不一致，身份复核失败")
                native_keys[i] = key
                seen.setdefault(i, []).append(
                    dict(sequence=frame.sequence, pixel=px, native_key=key)
                )
        targets = []
        for i in sorted(seen):
            targets.append(
                dict(
                    index=i,
                    board_point_m=self.objects[i].tolist(),
                    point_m=ref["xyz"][i],
                    observations=seen[i],
                    native_key=native_keys[i],
                )
            )
        tilt = math.degrees(math.acos(min(1, abs(ref["board_to_base"][2][2]))))
        return dict(
            reference=ref,
            reference_sequence=frames[best].sequence,
            targets=targets,
            pattern=self.workflow.pattern_config,
            pattern_source=self.source,
            pattern_selection=self.selection,
            pattern_sha256=self.workflow.pattern_sha256,
            tilt_deg=tilt,
            max_scatter_m=scatter,
            frames=[
                dict(
                    sequence=f.sequence,
                    received_unix=f.received_at_unix,
                    ids=v["observation"]["corner_indices"],
                    native_identity=v["observation"]["native_identity"],
                    rms_px=v["pose"]["reprojection_rms_px"],
                )
                for f, v in zip(frames, readings, strict=True)
            ],
        )
