"""Retained image/robot correspondences and versioned planar fits. Public units: SI."""

import copy
import hashlib
import json
import threading
import time
import uuid
from dataclasses import asdict

import cv2
import numpy as np

from robot_calibration.capture import ID, CaptureSessions, atomic_json, safe_child
from robot_calibration.planar import PlanarCalibration


def pose_values(pose):
    p, q = np.asarray(pose["position"], float), np.asarray(pose["orientation"], float)
    if p.shape != (3,) or q.shape != (4,) or not np.isfinite(np.r_[p, q]).all():
        raise ValueError("需要有限的 XYZ / xyzw 机器人实测位姿")
    if abs(np.linalg.norm(q) - 1) > 1e-3:
        raise ValueError("机器人姿态四元数必须归一化")
    return p, q / np.linalg.norm(q)


def pose_delta(a, b):
    pa, qa = pose_values(a)
    pb, qb = pose_values(b)
    return float(np.linalg.norm(pa - pb)), float(2 * np.arccos(np.clip(abs(qa @ qb), 0, 1)))


class PlaneSessions(CaptureSessions):
    def __init__(self, root, mode):
        super().__init__(root, mode)
        self.lock = threading.RLock()

    def create(
        self,
        *,
        camera_id,
        robot_id,
        frame_id,
        setup_id,
        frames,
        pose,
        image_size,
        binding,
        name="",
        plane_z_m=None,
        max_error_m=None,
        validation_profile="standard",
        correspondence_mode="free",
        lens=None,
    ):
        if correspondence_mode not in {"free", "fixed_points"}:
            raise ValueError("对应点模式须为 free 或 fixed_points")
        if validation_profile not in {"standard", "workflow"}:
            raise ValueError("验证配置须为 standard 或 workflow")
        workflow = validation_profile == "workflow"
        if max_error_m is None:
            max_error_m = 0.010 if workflow else 0.001
        for identity in (camera_id, robot_id, setup_id):
            if not isinstance(identity, str) or not ID.fullmatch(identity):
                raise ValueError("相机、机器人和安装批次需要有效身份")
        if not isinstance(frame_id, str) or not frame_id or not isinstance(frames, dict):
            raise ValueError("需要机器人基坐标名称和坐标配置快照")
        if not isinstance(name, str) or len(name) > 120:
            raise ValueError("会话名称过长")
        position, orientation = pose_values(pose)
        z = float(position[2] if plane_z_m is None else plane_z_m)
        if not np.isfinite(z) or not np.isfinite(max_error_m) or not 0 < max_error_m <= 0.02:
            raise ValueError("高度必须有限，误差限须在 0–0.02 m 之间")
        # Version one uses base XY and a horizontal plane; do not mislabel a custom reference.
        reference = frames.get("reference")
        if reference is None or pose_delta(
            reference, dict(position=[0, 0, 0], orientation=[0, 0, 0, 1])
        ) != (0.0, 0.0):
            raise ValueError("第一版要求机器人参考坐标与基坐标一致")
        if len(image_size) != 2 or any(type(x) is not int or x <= 1 for x in image_size):
            raise ValueError("无效图像尺寸")
        # Validate optional intrinsics using the existing geometry contract.
        lens = lens or {}
        if set(lens) - {"camera_matrix", "distortion"}:
            raise ValueError("镜头参数仅支持 camera_matrix 和 distortion")
        w, h = image_size
        PlanarCalibration(
            np.eye(3).tolist(),
            image_size,
            [[0, 0], [w - 1, 0], [w - 1, h - 1], [0, h - 1]],
            frame_id,
            z * 1000,
            0,
            0,
            **lens,
        )
        identity = time.strftime("%Y%m%d_%H%M%S") + "_" + uuid.uuid4().hex[:12]
        value = dict(
            schema_version=1,
            acquisition_mode=self.mode,
            id=identity,
            created_unix=time.time(),
            name=name or identity,
            camera_id=camera_id,
            robot_id=robot_id,
            frame_id=frame_id,
            setup_id=setup_id,
            camera_mount="fixed",
            frames=copy.deepcopy(frames),
            binding=copy.deepcopy(binding),
            image_size=list(image_size),
            plane_z_m=z,
            orientation=orientation.tolist(),
            validation_profile=validation_profile,
            correspondence_mode=correspondence_mode,
            pose_initialized=correspondence_mode != "fixed_points" or plane_z_m is not None,
            reference=None,
            height_tolerance_m=0.005 if workflow else 0.001,
            angle_tolerance_rad=0.05 if workflow else 0.01,
            max_error_m=float(max_error_m),
            lens=copy.deepcopy(lens),
            samples=[],
            sample_count=0,
            solutions=[],
            current_solution=None,
            active_solution=None,
            events=[],
        )
        with self.lock:
            self.directory(identity).mkdir(parents=True, exist_ok=False)
            atomic_json(self.directory(identity) / "session.json", value)
        return value

    def check_context(self, value, state, image_size, binding):
        if state.get("frames") != value["frames"] or binding != value["binding"]:
            raise ValueError("机器人坐标、模型或设备来源已变化，请重新创建会话")
        if list(image_size) != value["image_size"]:
            raise ValueError("相机分辨率已变化，请重新标定")

    def set_reference(self, identity, *, image, anchors, source, fixed_confirmed, detection=None):
        with self.lock:
            value = self.read(identity)
            if value.get("correspondence_mode") != "fixed_points" or fixed_confirmed is not True:
                raise ValueError("固定点会话需要确认标定板、标记物与相机保持固定")
            if value["samples"]:
                raise ValueError("已有机器人对应记录，不能替换底图；请创建新会话")
            if [image.shape[1], image.shape[0]] != value["image_size"]:
                raise ValueError("固定点底图尺寸不符")
            if not isinstance(anchors, list) or not 5 <= len(anchors) <= 2000:
                raise ValueError("底图至少需要五个固定点，四个拟合并保留新点验证")
            ids = [a["id"] for a in anchors]
            pixels = np.asarray([a["pixel"] for a in anchors], float)
            if (
                any(not isinstance(i, str) or not ID.fullmatch(i) for i in ids)
                or len(set(ids)) != len(ids)
                or pixels.shape != (len(ids), 2)
                or not np.isfinite(pixels).all()
                or (pixels < 0).any()
                or (pixels >= value["image_size"]).any()
                or len(np.unique(pixels, axis=0)) != len(pixels)
                or np.linalg.matrix_rank(pixels - pixels.mean(axis=0)) < 2
            ):
                raise ValueError("固定点需要唯一编号、图内坐标且不能共线")
            ok, png = cv2.imencode(".png", image)
            if not ok:
                raise ValueError("无法保存固定点底图")
            ref_id = "reference_" + uuid.uuid4().hex[:12]
            reference = dict(
                id=ref_id,
                image=ref_id + ".png",
                image_sha256=hashlib.sha256(png.tobytes()).hexdigest(),
                anchors=copy.deepcopy(anchors),
                source=copy.deepcopy(source),
                detection=copy.deepcopy(detection),
                fixed_confirmed=True,
                created_unix=time.time(),
            )
            (self.directory(identity) / reference["image"]).write_bytes(png.tobytes())
            value["reference"] = reference
            atomic_json(self.directory(identity) / "session.json", value)
            return reference

    def append(
        self,
        identity,
        *,
        image,
        pixel,
        before,
        after,
        binding,
        role,
        snapshot_id,
        source=None,
        anchor_id=None,
        alignment_confirmed=False,
        alignment_source="operator_confirmed",
        alignment_evidence=None,
        reference_unchanged_confirmed=False,
        reference_check=None,
    ):
        if role not in {"fit", "validation"}:
            raise ValueError("样本用途必须为 fit 或 validation")
        with self.lock:
            value = self.read(identity)
            size = [int(image.shape[1]), int(image.shape[0])]
            self.check_context(value, before, size, binding)
            self.check_context(value, after, size, binding)
            if any(s["snapshot_id"] == snapshot_id for s in value["samples"]):
                raise ValueError("此冻结图像已记录，请在新位置重新冻结采样")
            if role == "validation" and not value["current_solution"]:
                raise ValueError("先求解，再采集新的验证点")
            anchor = None
            if value.get("correspondence_mode") == "fixed_points":
                reference = value.get("reference")
                if not reference:
                    raise ValueError("请先保存固定点底图")
                self._verify_images(identity, [reference])
                anchor = next((a for a in reference["anchors"] if a["id"] == anchor_id), None)
                if (
                    not anchor
                    or alignment_confirmed is not True
                    or reference_unchanged_confirmed is not True
                ):
                    raise ValueError("请选择固定点并确认 TCP 已对准、标定板与相机未移动")
                if alignment_source not in {"operator_confirmed", "external_visual_confirmation"}:
                    raise ValueError("未知对准确认来源")
                if alignment_source == "external_visual_confirmation":
                    evidence = alignment_evidence if isinstance(alignment_evidence, dict) else {}
                    cameras = evidence.get("observer_camera_ids")
                    digest = evidence.get("artifact_sha256")
                    method = evidence.get("method")
                    if (
                        not isinstance(method, str)
                        or not method.strip()
                        or len(method) > 256
                        or not isinstance(digest, str)
                        or len(digest) != 64
                        or any(c not in "0123456789abcdef" for c in digest)
                        or not isinstance(cameras, list)
                        or len(cameras) < 2
                        or any(
                            not isinstance(c, str) or not c.strip() or len(c) > 128 for c in cameras
                        )
                        or len(set(cameras)) != len(cameras)
                    ):
                        raise ValueError("外部视觉确认需要方法、证据 SHA256 和至少两个不同观察相机")
                    alignment_evidence = dict(
                        method=method,
                        artifact_sha256=digest,
                        observer_camera_ids=list(cameras),
                        verified_by_node=False,
                    )
                elif alignment_evidence is not None:
                    raise ValueError("视觉证据须明确使用外部视觉确认来源")
                if role == "validation" and any(
                    s.get("anchor_id") == anchor_id and s["role"] == "fit" and s["enabled"]
                    for s in value["samples"]
                ):
                    raise ValueError("独立验证必须选择未参与拟合的固定点")
                if role == "validation" and any(
                    s.get("anchor_id") == anchor_id
                    and s["role"] == "validation"
                    and s["enabled"]
                    and s["solution_id"] == value["current_solution"]
                    for s in value["samples"]
                ):
                    raise ValueError("此验证固定点已采集，请选择另一点或排除旧记录")
                if pixel is not None and not np.allclose(pixel, anchor["pixel"], atol=1e-6, rtol=0):
                    raise ValueError("固定点像素必须来自已保存底图")
                pixel = anchor["pixel"]
            p = np.asarray(pixel, float)
            if p.shape != (2,) or not np.isfinite(p).all() or (p < 0).any() or (p >= size).any():
                raise ValueError("点选位置必须在原图范围内")
            distance, angle = pose_delta(before["tcp_pose"], after["tcp_pose"])
            if distance > 0.0003 or angle > 0.003:
                raise ValueError("冻结期间机器人未保持静止")
            if anchor and not value.get("pose_initialized", True):
                value["plane_z_m"] = after["tcp_pose"]["position"][2]
                value["orientation"] = list(after["tcp_pose"]["orientation"])
                value["pose_initialized"] = True
            for state in (before, after):
                xyz, _ = pose_values(state["tcp_pose"])
                fixed = dict(position=xyz.tolist(), orientation=value["orientation"])
                if abs(xyz[2] - value["plane_z_m"]) > value["height_tolerance_m"]:
                    raise ValueError("当前位置 Z 与会话标定高度不一致")
                if pose_delta(state["tcp_pose"], fixed)[1] > value["angle_tolerance_rad"]:
                    raise ValueError("工具朝向已改变；本会话要求固定朝向")
            ok, png = cv2.imencode(".png", image)
            if not ok:
                raise ValueError("无法保存原图")
            sample_id = "point_" + uuid.uuid4().hex[:12]
            sample = dict(
                id=sample_id,
                snapshot_id=snapshot_id,
                source=copy.deepcopy(source),
                role=role,
                solution_id=value["current_solution"] if role == "validation" else None,
                pixel=p.tolist(),
                xy_m=after["tcp_pose"]["position"][:2],
                before=copy.deepcopy(before),
                after=copy.deepcopy(after),
                image=sample_id + ".png",
                image_sha256=hashlib.sha256(png.tobytes()).hexdigest(),
                created_unix=time.time(),
                enabled=True,
            )
            if anchor:
                sample.update(
                    anchor_id=anchor_id,
                    reference_id=reference["id"],
                    alignment_source=alignment_source,
                    alignment_evidence=copy.deepcopy(alignment_evidence),
                    reference_unchanged_confirmed=True,
                    reference_check=copy.deepcopy(reference_check),
                )
            (self.directory(identity) / sample["image"]).write_bytes(png.tobytes())
            value["samples"].append(sample)
            value["sample_count"] = len(value["samples"])
            value["active_solution"] = None
            if role == "fit":
                value["current_solution"] = None
            else:
                result = self.solution(identity)
                result["validation"] = None
                atomic_json(self.directory(identity) / (result["id"] + ".json"), result)
            atomic_json(self.directory(identity) / "session.json", value)
            return sample

    def exclude(self, identity, sample_id):
        with self.lock:
            value = self.read(identity)
            sample = next((s for s in value["samples"] if s["id"] == sample_id), None)
            if sample is None:
                raise ValueError("未知样本")
            sample["enabled"] = False
            value["active_solution"] = None
            if sample["role"] == "fit":
                value["current_solution"] = None
            elif value["current_solution"]:
                result = self.solution(identity)
                result["validation"] = None
                atomic_json(self.directory(identity) / (result["id"] + ".json"), result)
            atomic_json(self.directory(identity) / "session.json", value)

    def _verify_images(self, identity, samples):
        for sample in samples:
            if (
                hashlib.sha256(
                    safe_child(self.directory(identity), sample["image"]).read_bytes()
                ).hexdigest()
                != sample["image_sha256"]
            ):
                raise ValueError("采集原图已改变")

    def solve(self, identity):
        with self.lock:
            value = self.read(identity)
            samples = [s for s in value["samples"] if s["role"] == "fit" and s["enabled"]]
            self._verify_images(identity, samples)
            fitting, repetitions = samples, []
            if value.get("correspondence_mode") == "fixed_points":
                self._verify_images(identity, [value["reference"]])
                fitting = []
                for anchor_id in dict.fromkeys(s["anchor_id"] for s in samples):
                    group = [s for s in samples if s["anchor_id"] == anchor_id]
                    xy = np.array([s["xy_m"] for s in group])
                    mean = xy.mean(axis=0)
                    fitting.append(dict(pixel=group[0]["pixel"], xy_m=mean.tolist()))
                    repetitions.append(
                        dict(
                            anchor_id=anchor_id,
                            count=len(group),
                            xy_mean_m=mean.tolist(),
                            max_deviation_m=float(np.linalg.norm(xy - mean, axis=1).max()),
                        )
                    )
            model = PlanarCalibration.fit(
                [s["pixel"] for s in fitting],
                np.array([s["xy_m"] for s in fitting]) * 1000,
                value["image_size"],
                value["frame_id"],
                value["plane_z_m"] * 1000,
                max_error_mm=value["max_error_m"] * 1000,
                **value["lens"],
            )
            errors = [
                np.linalg.norm(
                    np.array(
                        [
                            model.project(s["pixel"], value["image_size"])[k]
                            for k in ("x_mm", "y_mm")
                        ]
                    )
                    / 1000
                    - s["xy_m"]
                )
                for s in samples
            ]
            if max(errors) > value["max_error_m"]:
                raise ValueError("重复对点的原始误差超过阈值，请检查对应记录")
            result = dict(
                id="solution_" + uuid.uuid4().hex[:12],
                created_unix=time.time(),
                model=asdict(model),
                fit_ids=[s["id"] for s in samples],
                validation=None,
                fit_rmse_m=float(np.sqrt(np.mean(np.square(errors)))),
                fit_max_error_m=float(max(errors)),
                unique_fit_points=len(fitting),
                repetitions=repetitions,
                validation_profile=value.get("validation_profile", "standard"),
                scope=(
                    "Workflow-only XY mapping with relaxed tolerances; no precision, contact or pick acceptance"
                    if value.get("validation_profile") == "workflow"
                    else "XY mapping for this fixed camera, height, tool and orientation; no motion or pick validation"
                ),
            )
            atomic_json(self.directory(identity) / (result["id"] + ".json"), result)
            value["solutions"].append(dict(id=result["id"], status="computed"))
            value["current_solution"] = result["id"]
            value["active_solution"] = None
            atomic_json(self.directory(identity) / "session.json", value)
            return result

    def solution(self, identity):
        value = self.read(identity)
        if not value["current_solution"]:
            return None
        return json.loads(
            safe_child(self.directory(identity), value["current_solution"] + ".json").read_text()
        )

    def validate(self, identity):
        with self.lock:
            value, result = self.read(identity), self.solution(identity)
            if result is None:
                raise ValueError("先运行平面求解")
            samples = [
                s
                for s in value["samples"]
                if s["role"] == "validation" and s["enabled"] and s["solution_id"] == result["id"]
            ]
            self._verify_images(identity, samples)
            if value.get("reference"):
                self._verify_images(identity, [value["reference"]])
            report = PlanarCalibration(**result["model"]).validate(
                [s["pixel"] for s in samples],
                np.array([s["xy_m"] for s in samples]) * 1000,
                value["image_size"],
                value["frame_id"],
                value["plane_z_m"] * 1000,
                max_error_mm=value["max_error_m"] * 1000,
            )
            result["validation"] = dict(
                report,
                validation_profile=value.get("validation_profile", "standard"),
                sample_ids=[s["id"] for s in samples],
                rmse_m=report["rmse_mm"] / 1000,
                max_error_m=report["max_error_mm"] / 1000,
            )
            value["active_solution"] = None
            atomic_json(self.directory(identity) / (result["id"] + ".json"), result)
            atomic_json(self.directory(identity) / "session.json", value)
            return result["validation"]

    def activate(self, identity):
        with self.lock:
            value, result = self.read(identity), self.solution(identity)
            if not result or not (result.get("validation") or {}).get("passed"):
                raise ValueError("需要当前解的新位置验证通过后才能启用")
            value["active_solution"] = result["id"]
            atomic_json(self.directory(identity) / "session.json", value)
            return dict(
                active=True,
                solution_id=result["id"],
                motion_authorized=False,
                validation_profile=value.get("validation_profile", "standard"),
                scope=result["scope"],
            )

    def project(self, identity, pixel, *, preview=False):
        value, result = self.read(identity), self.solution(identity)
        if result is None:
            raise ValueError("尚无平面映射")
        active = value["active_solution"] == result["id"]
        if not preview and not active:
            raise ValueError("平面映射尚未验证启用；可使用 preview 查看候选坐标")
        point = PlanarCalibration(**result["model"]).project(pixel, value["image_size"])
        return dict(
            position_m=[point[k] / 1000 for k in ("x_mm", "y_mm", "z_mm")],
            orientation_xyzw=value["orientation"],
            frame_id=value["frame_id"],
            robot_id=value["robot_id"],
            camera_id=value["camera_id"],
            setup_id=value["setup_id"],
            solution_id=result["id"],
            active=active,
            validation_profile=value.get("validation_profile", "standard"),
            acquisition_mode=self.mode,
            motion_authorized=False,
            scope=result["scope"],
        )
