"""Fixed-point TCP position calibration. No robot commands or ROS dependencies.

All input matrices map the tool mounting frame (flange) into the robot base.
The unknown tool point p and fixed reference c satisfy R_i p + t_i = c.
Tool orientation cannot be measured by this experiment.
"""

import numpy as np
from scipy.spatial.transform import Rotation


def pose_matrix(pose):
    try:
        position = np.asarray(pose["position"], dtype=float)
        quaternion = np.asarray(pose["orientation"], dtype=float)
    except (TypeError, KeyError) as exc:
        raise ValueError("缺少实测位姿或工具坐标配置") from exc
    if position.shape != (3,) or quaternion.shape != (4,):
        raise ValueError("位姿需要 XYZ 和 xyzw 四元数")
    if not np.isfinite(np.r_[position, quaternion]).all():
        raise ValueError("位姿必须为有限数值")
    if abs(np.linalg.norm(quaternion) - 1) > 1e-3:
        raise ValueError("姿态四元数必须归一化")
    result = np.eye(4)
    result[:3, :3] = Rotation.from_quat(quaternion).as_matrix()
    result[:3, 3] = position
    return result


def flange_from_state(state):
    """Undo the configured tool, not the reference: tcp_pose is in base coordinates."""
    try:
        tcp, tool = state["tcp_pose"], state["frames"]["tool"]
    except (TypeError, KeyError) as exc:
        raise ValueError("缺少实测 TCP 或采样时工具配置，无法恢复法兰位姿") from exc
    return pose_matrix(tcp) @ np.linalg.inv(pose_matrix(tool))


def transforms(values):
    matrices = np.asarray(values, dtype=float)
    if matrices.ndim != 3 or matrices.shape[1:] != (4, 4) or not np.isfinite(matrices).all():
        raise ValueError("需要有限的 N×4×4 法兰到基座矩阵")
    rotation = matrices[:, :3, :3]
    if (
        not np.allclose(matrices[:, 3], [0, 0, 0, 1], atol=1e-8, rtol=0)
        or not np.allclose(rotation.transpose(0, 2, 1) @ rotation, np.eye(3), atol=1e-6)
        or not np.allclose(np.linalg.det(rotation), 1, atol=1e-6)
    ):
        raise ValueError("输入必须为刚体变换，不能包含缩放或反射")
    return matrices


def point_errors(flange_to_base, tcp_in_flange_m, reference_in_base_m):
    matrices = transforms(flange_to_base)
    point, reference = np.asarray(tcp_in_flange_m), np.asarray(reference_in_base_m)
    if (
        point.shape != (3,)
        or reference.shape != (3,)
        or not np.isfinite(np.r_[point, reference]).all()
    ):
        raise ValueError("TCP 与固定参考点必须为有限三维坐标")
    predicted = matrices[:, :3, :3] @ point + matrices[:, :3, 3]
    residuals = predicted - reference
    errors = np.linalg.norm(residuals, axis=1)
    return dict(
        predicted_points_base_m=predicted.tolist(),
        residual_vectors_m=residuals.tolist(),
        errors_m=errors.tolist(),
        rms_m=float(np.sqrt(np.mean(errors**2))),
        max_m=float(np.max(errors)),
    )


def fit_fixed_point(flange_to_base, *, max_condition=100.0):
    """Solve all supplied samples by SVD, rejecting unobservable/weak excitation.

    No automatic outlier deletion. Centering eliminates the nuisance fixed point
    and measures observability of the three tool coordinates directly.
    """
    matrices = transforms(flange_to_base)
    if len(matrices) < 4:
        raise ValueError("至少记录四个不同朝向的拟合姿态，建议 12–20 个")
    if not np.isfinite(max_condition) or max_condition <= 1:
        raise ValueError("无效条件数上限")
    rotations, translations = matrices[:, :3, :3], matrices[:, :3, 3]
    design = (rotations - rotations.mean(axis=0)).reshape(-1, 3)
    target = -(translations - translations.mean(axis=0)).reshape(-1)
    singular = np.linalg.svd(design, compute_uv=False)
    rank = int(np.sum(singular > max(1e-10, singular[0] * 1e-8)))
    if rank != 3:
        raise ValueError(
            f"TCP 位置不可唯一确定（秩 {rank}/3）：需要绕至少两个不同方向转动；"
            "SCARA 单轴旋转需额外的轴向长度基准，本节点不猜测 Z"
        )
    condition = float(singular[0] / singular[-1])
    excitation = float(singular[-1] / np.sqrt(len(matrices)))
    if condition > max_condition or excitation < 0.02:
        raise ValueError("姿态变化不足或近退化，请增加不同方向的倾角后重新求解")
    point = np.linalg.lstsq(design, target, rcond=None)[0]
    reference = np.mean(rotations @ point + translations, axis=0)
    return dict(
        method="fixed_point_svd",
        tcp_position_in_flange_m=point.tolist(),
        reference_position_in_base_m=reference.tolist(),
        orientation_calibrated=False,
        rank=rank,
        singular_values=singular.tolist(),
        condition_number=condition,
        minimum_excitation=excitation,
        sample_count=len(matrices),
        **point_errors(matrices, point, reference),
    )
