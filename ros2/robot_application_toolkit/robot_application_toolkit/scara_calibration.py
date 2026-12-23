"""SCARA TCP and reference fitting from measured poses, without ROS or controller IO."""

import math

import numpy as np

from . import scara_geometry as geometry
from .tcp_configuration import TcpConfiguration


def _number(value, limit, field):
    if type(value) not in (float, int) or not math.isfinite(value) or abs(value) > limit:
        raise ValueError(f"{field} must be finite and within ±{limit} m")
    return float(value)


def _metrics(residual):
    errors = np.linalg.norm(residual, axis=1)
    return dict(
        count=len(errors),
        residual_vectors_m=residual.tolist(),
        errors_m=errors.tolist(),
        rms_m=float(np.sqrt(np.mean(errors**2))) if len(errors) else None,
        max_m=float(np.max(errors)) if len(errors) else None,
    )


def _fit_roles(samples):
    if not isinstance(samples, list) or not all(
        isinstance(s, dict) and s.get("role") in ("fit", "validation") for s in samples
    ):
        raise ValueError("Choose fit or validation for each sample")
    fit = np.array([s["role"] == "fit" for s in samples], dtype=bool)
    if fit.sum() < 3:
        raise ValueError("至少需要三个独立的拟合样本，验证点不参与拟合")
    return fit


def _evaluate(residuals, fit, tolerance_m, reason="", **details):
    training = _metrics(residuals[fit])
    validation = _metrics(residuals[~fit])
    if not reason:
        if not validation["count"]:
            reason = "需要至少一个未参与拟合的独立验证点"
        elif training["max_m"] > tolerance_m:
            reason = "拟合最大残差超过容差"
        elif validation["max_m"] > tolerance_m:
            reason = "独立验证最大残差超过容差"
    return dict(
        fit=training,
        validation=validation,
        applicable=not reason,
        reason=reason,
        tolerance_m=tolerance_m,
        physical_accuracy_verified=False,
        **details,
    )


def validate_tolerance(value):
    value = _number(value, 0.005, "tolerance_m")
    if value <= 0:
        raise ValueError("tolerance_m must be positive")
    return value


def validate_height(reference_z_m, height_source):
    if reference_z_m is None:
        if height_source is not None:
            raise ValueError("height_source requires reference_z_m")
        return None, None
    if not isinstance(height_source, str) or not height_source.strip() or len(height_source) > 256:
        raise ValueError("基准高度必须附实测来源，不能通过单轴旋转猜测 Z")
    return _number(reference_z_m, 2.0, "reference_z_m"), height_source.strip()


def fit_tcp(samples, *, reference_z_m=None, height_source=None, tolerance_m=0.0005):
    """Solve R_i p + t_i = c in XY after eliminating the unknown fixed point c."""
    tolerance_m = validate_tolerance(tolerance_m)
    reference_z_m, height_source = validate_height(reference_z_m, height_source)
    fit = _fit_roles(samples)
    coordinates = np.asarray([geometry.xyzr(s["flange_pose"]) for s in samples])
    yaw = coordinates[:, 3]
    xy = coordinates[:, :2]
    for i, angle in enumerate(yaw):
        if any(abs(geometry.wrap(angle - previous)) < math.radians(2) for previous in yaw[:i]):
            raise ValueError("拟合与验证均需独立腕角；重复采样请先移除原样本")
    c, s = np.cos(yaw), np.sin(yaw)
    rotations = np.stack((c, -s, s, c), axis=-1).reshape(-1, 2, 2)
    design = (rotations[fit] - rotations[fit].mean(axis=0)).reshape(-1, 2)
    target = -(xy[fit] - xy[fit].mean(axis=0)).reshape(-1)
    point, _, rank, singular = np.linalg.lstsq(design, target, rcond=None)
    excitation = float(singular[-1] / np.sqrt(fit.sum()))
    if rank != 2 or excitation < 0.1:
        raise ValueError("拟合腕角分布过窄，增加绕 Z 轴转角跨度")
    predicted = rotations @ point + xy
    center = predicted[fit].mean(axis=0)
    residuals = predicted - center
    dz, candidate = None, None
    if reference_z_m is not None:
        dz = float(reference_z_m - coordinates[fit, 2].mean())
        residuals = np.column_stack((residuals, coordinates[:, 2] + dz - reference_z_m))
        candidate = geometry.pose(*point.tolist(), dz, 0.0)
        TcpConfiguration("flange", {"definitions": {"candidate": candidate}})
    return _evaluate(
        residuals,
        fit,
        tolerance_m,
        reason="未提供基座下的实测针尖高度，仅能求解 XY" if dz is None else "",
        method="scara_fixed_point_xy",
        pose=candidate,
        position_m=[*point.tolist(), dz],
        reference_base_m=[*center.tolist(), reference_z_m],
        height_source=height_source,
        z_from_external_reference=dz is not None,
        orientation_calibrated=False,
        rank=int(rank),
        excitation=excitation,
    )


def fit_reference(samples, *, tolerance_m=0.0005):
    """Rigid yaw and XYZ translation from known fixture points into measured base TCPs."""
    tolerance_m = validate_tolerance(tolerance_m)
    fit = _fit_roles(samples)
    source = np.asarray([geometry.vector(s["point_m"], 3) for s in samples], dtype=float)
    measured = np.asarray([geometry.xyzr(s["tcp_pose"])[:3] for s in samples])
    if np.any(np.abs(source) > 2.0):
        raise ValueError("Reference input must be in metres, within ±2 m")
    for points in (source, measured):
        for i, point in enumerate(points):
            if any(np.linalg.norm(point[:2] - p[:2]) < 0.0005 for p in points[:i]):
                raise ValueError("参考点或实测位置重复，请使用独立点")
    origin, center = source[fit].mean(axis=0), measured[fit].mean(axis=0)
    src = (source - origin)[:, :2]
    dst = (measured - center)[:, :2]
    for points in (src[fit], dst[fit]):
        singular = np.linalg.svd(points, compute_uv=False)
        if singular[-1] / np.sqrt(len(points)) < 0.001 or singular[-1] < singular[0] * 0.01:
            raise ValueError("参考点过近或近共线，请在平面上选取分散的拟合点")
    dot = np.sum(src[fit] * dst[fit])
    cross = np.sum(src[fit, 0] * dst[fit, 1] - src[fit, 1] * dst[fit, 0])
    if math.hypot(dot, cross) < 1e-12:
        raise ValueError("参考坐标旋转不可观，请检查配对顺序")
    yaw = math.atan2(cross, dot)
    c, s = math.cos(yaw), math.sin(yaw)
    rotation = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    translation = center - rotation @ origin
    # A mirror cannot be represented by a yaw rotation, even under a loose tolerance.
    if np.linalg.det(src[fit].T @ dst[fit]) <= 0:
        raise ValueError("点序镜像或坐标配对退化，不能用翻转代替刚体旋转")
    residuals = source @ rotation.T + translation - measured
    return _evaluate(
        residuals,
        fit,
        tolerance_m,
        method="scara_reference_xyz_yaw",
        pose=geometry.pose(*translation.tolist(), yaw),
        yaw_rad=yaw,
        orientation_calibrated="yaw_only",
    )
