"""Versioned TCP observations and results; preserves raw feedback and exclusions."""

import copy
import time
import uuid

import numpy as np
from robot_calibration.capture import ID, CaptureSessions, atomic_json, safe_child
from robot_calibration.geometry import pose_matrix
from scipy.spatial.transform import Rotation

from .geometry import fit_fixed_point, flange_from_state, point_errors


def distinct_pose(a, b):
    a, b = np.asarray(a), np.asarray(b)
    return (
        np.linalg.norm(a[:3, 3] - b[:3, 3]) > 0.001
        or Rotation.from_matrix(a[:3, :3].T @ b[:3, :3]).magnitude() > 0.02
    )


def fit_scara(matrices, datum):
    """Fit yaw-only measurements without importing a vendor controller."""
    from robot_application_toolkit.motion_planning import matrix_pose
    from robot_application_toolkit.scara_calibration import fit_tcp

    fit = fit_tcp(
        [dict(role="fit", flange_pose=matrix_pose(np.asarray(m))) for m in matrices], **datum
    )
    point, reference = fit["position_m"], fit["reference_base_m"]
    return dict(
        method=fit["method"],
        rank=fit["rank"],
        minimum_excitation=fit["excitation"],
        tcp_position_in_flange_m=point,
        reference_position_in_base_m=reference,
        height_source=fit["height_source"],
        z_from_external_reference=True,
        sample_count=len(matrices),
        orientation_calibrated=False,
        **point_errors(matrices, point, reference),
    )


class TcpSessions(CaptureSessions):
    def create(
        self, *, robot_id, setup_id, tool_id, name, frames, binding, joint_names, scara=None
    ):
        for identity in (robot_id, setup_id, tool_id):
            if not isinstance(identity, str) or not ID.fullmatch(identity):
                raise ValueError("机器人、固定针尖批次及工作工具需要有效身份")
        if not isinstance(name, str) or len(name) > 120:
            raise ValueError("会话名称最长 120 字符")
        pose_matrix(frames["tool"])
        pose_matrix(frames["reference"])
        if (
            not isinstance(joint_names, list)
            or not joint_names
            or any(not isinstance(n, str) or not n for n in joint_names)
            or len(set(joint_names)) != len(joint_names)
        ):
            raise ValueError("需要唯一且非空的关节身份")
        if scara is not None:
            if (
                len(joint_names) != 4
                or not isinstance(scara, dict)
                or set(scara) != {"reference_z_m", "height_source"}
            ):
                raise ValueError("SCARA 对针需要四轴、基座下针尖高度和来源")
            z, source = scara["reference_z_m"], scara["height_source"]
            if (
                type(z) not in (int, float)
                or not np.isfinite(z)
                or abs(z) > 2
                or not isinstance(source, str)
                or not source.strip()
                or len(source) > 256
            ):
                raise ValueError("SCARA 需要有限的基座下针尖 Z（米）和实测来源")
        identity = time.strftime("%Y%m%d_%H%M%S") + "_" + uuid.uuid4().hex[:12]
        value = dict(
            schema_version=1,
            calibration_kind="fixed_point_tcp",
            acquisition_mode=self.mode,
            id=identity,
            name=name or identity,
            robot_id=robot_id,
            setup_id=setup_id,
            tool_id=tool_id,
            created_unix=time.time(),
            frames=copy.deepcopy(frames),
            joint_names=list(joint_names),
            scara=copy.deepcopy(scara),
            binding=copy.deepcopy(binding),
            acceptance_policy="operator_judgement",
            samples=[],
            sample_count=0,
            solutions=[],
            current_solution=None,
            validation=None,
            events=[],
            orientation_calibrated=False,
            controller_frame_installed=False,
        )
        with self.lock:
            self.directory(identity).mkdir(parents=True, exist_ok=False)
            self.save(value)
        return value

    def save(self, value):
        atomic_json(self.directory(value["id"]) / "session.json", value)

    def read(self, identity):
        value = super().read(identity)
        if value.get("calibration_kind") != "fixed_point_tcp":
            raise ValueError("所选记录不是固定针尖 TCP 会话")
        return value

    def list(self):
        return [v for v in super().list() if v.get("calibration_kind") == "fixed_point_tcp"]

    @staticmethod
    def check_context(value, state, binding):
        if (
            state.get("frames") != value["frames"]
            or binding != value["binding"]
            or state.get("joint_names") != value["joint_names"]
        ):
            raise ValueError("机器人、工具坐标、模型或反馈来源改变，请建立新会话")
        flange_from_state(state)

    def append(self, identity, *, before, after, binding, role, confirmed, note="", preview=None):
        if confirmed is not True:
            raise ValueError("请确认同一个实际工作点已对准未移动的固定针尖")
        if role not in {"fit", "validation"}:
            raise ValueError("采样用途须为 fit 或 validation")
        if not isinstance(note, str) or len(note) > 500:
            raise ValueError("采样备注最长 500 字符")
        with self.lock:
            value = self.read(identity)
            for state in (before, after):
                self.check_context(value, state, binding)
            matrix = flange_from_state(after).tolist()
            if value.get("scara"):
                rotation = np.asarray(matrix)[:3, :3]
                if not np.allclose(rotation[:, 2], [0, 0, 1], atol=1e-7):
                    raise ValueError("SCARA 法兰只允许绕基座 Z 旋转")
                if any(
                    not s["excluded"]
                    and Rotation.from_matrix(
                        np.asarray(s["flange_to_base"])[:3, :3].T @ rotation
                    ).magnitude()
                    < np.deg2rad(2)
                    for s in value["samples"]
                ):
                    raise ValueError("SCARA 拟合与验证姿态的腕角至少相差 2°")
            if role == "validation":
                if not value["current_solution"]:
                    raise ValueError("先求解，再记录新的独立验证姿态")
                if any(
                    not s["excluded"] and not distinct_pose(s["flange_to_base"], matrix)
                    for s in value["samples"]
                ):
                    raise ValueError("验证必须使用与已有记录不同的实际姿态")
            sample = dict(
                id="sample_" + uuid.uuid4().hex[:12],
                recorded_unix=time.time(),
                role=role,
                solution_id=value["current_solution"] if role == "validation" else None,
                alignment_source="operator_confirmed_fixed_point",
                alignment_confirmed=True,
                capture_policy="latest_measured_pose",
                pose_timestamp_unix=after.get("timestamp"),
                note=note,
                excluded=False,
                before=copy.deepcopy(before),
                after=copy.deepcopy(after),
                flange_to_base=matrix,
                preview=copy.deepcopy(preview),
            )
            value["samples"].append(sample)
            value["sample_count"] = len(value["samples"])
            if role == "fit":
                value["current_solution"] = None
            value["validation"] = None
            self.save(value)
            return sample

    def exclude(self, identity, sample_id, reason):
        if not isinstance(reason, str) or not reason.strip() or len(reason) > 500:
            raise ValueError("排除记录需要填写原因（最多 500 字符）")
        with self.lock:
            value = self.read(identity)
            sample = next((s for s in value["samples"] if s["id"] == sample_id), None)
            if sample is None or sample["excluded"]:
                raise ValueError("记录不存在或已排除")
            sample.update(excluded=True, exclusion_reason=reason, excluded_unix=time.time())
            value["events"].append(dict(kind="exclude", sample_id=sample_id, reason=reason))
            if sample["role"] == "fit":
                value["current_solution"] = None
            value["validation"] = None
            self.save(value)
            return sample

    def solve(self, identity):
        with self.lock:
            value = self.read(identity)
            samples = [s for s in value["samples"] if s["role"] == "fit" and not s["excluded"]]
            try:
                matrices = [s["flange_to_base"] for s in samples]
                if value.get("scara"):
                    result = fit_scara(matrices, value["scara"])
                else:
                    result = fit_fixed_point(matrices)
            except ValueError as exc:
                value["events"].append(
                    dict(kind="solve_rejected", message=str(exc), time_unix=time.time())
                )
                self.save(value)
                raise
            solution_id = "solution_" + uuid.uuid4().hex[:12]
            result.update(
                id=solution_id,
                session_id=identity,
                acquisition_mode=self.mode,
                created_unix=time.time(),
                sample_ids=[s["id"] for s in samples],
                acceptance_policy="operator_judgement",
                candidate_tool=dict(
                    position=result["tcp_position_in_flange_m"],
                    orientation=value["frames"]["tool"]["orientation"],
                ),
                orientation_source="retained_from_session_tool_not_calibrated",
                frames=value["frames"],
                binding=value["binding"],
                setup_id=value["setup_id"],
                tool_id=value["tool_id"],
                controller_frame_installed=False,
                physical_accuracy_verified=False,
            )
            atomic_json(self.directory(identity) / (solution_id + ".json"), result)
            value["solutions"].append(solution_id)
            value["current_solution"] = solution_id
            value["validation"] = None
            self.save(value)
            return result

    def solution(self, identity):
        import json

        value = self.read(identity)
        solution_id = value["current_solution"]
        if not solution_id:
            return None
        return json.loads(safe_child(self.directory(identity), solution_id + ".json").read_text())

    def validate(self, identity):
        with self.lock:
            value = self.read(identity)
            solution = self.solution(identity)
            if solution is None:
                raise ValueError("请先完成求解")
            samples = [
                s
                for s in value["samples"]
                if s["role"] == "validation"
                and not s["excluded"]
                and s["solution_id"] == solution["id"]
            ]
            if len(samples) < 3:
                raise ValueError("当前解至少需要三个新的独立验证姿态")
            result = point_errors(
                [s["flange_to_base"] for s in samples],
                solution["tcp_position_in_flange_m"],
                solution["reference_position_in_base_m"],
            )
            result.update(
                solution_id=solution["id"],
                sample_ids=[s["id"] for s in samples],
                created_unix=time.time(),
                acceptance_policy="operator_judgement",
                scope="operator_aligned_fixed_point_position_consistency",
                orientation_calibrated=False,
                physical_accuracy_verified=False,
            )
            value["validation"] = result
            value["events"].append(dict(kind="validation", result=result))
            self.save(value)
            return result
