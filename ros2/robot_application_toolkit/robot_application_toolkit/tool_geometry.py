"""Robot-independent tool geometry and pivot calibration (metres, quaternion xyzw)."""

import numpy as np


def pose_matrix(pose):
    position = np.asarray(pose["position"], dtype=float)
    quaternion = np.asarray(pose["orientation"], dtype=float)
    if position.shape != (3,) or quaternion.shape != (4,):
        raise ValueError("pose requires position[3] and orientation[4]")
    if not np.isfinite(position).all() or not np.isfinite(quaternion).all():
        raise ValueError("pose values must be finite")
    norm = np.linalg.norm(quaternion)
    if abs(norm - 1) > 1e-3:
        raise ValueError("orientation must be a unit quaternion")
    x, y, z, w = quaternion / norm
    result = np.eye(4)
    result[:3, 3] = position
    result[:3, :3] = [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
    return result


def tool_point(pose, offset_m):
    """Physical tip position from an existing controller TCP and a local offset."""
    offset = np.asarray(offset_m, dtype=float)
    if offset.shape != (3,) or not np.isfinite(offset).all():
        raise ValueError("offset must contain three finite metres")
    matrix = pose_matrix(pose)
    return (matrix[:3, 3] + matrix[:3, :3] @ offset).tolist()


def controller_pose_for_tip(tip_position, orientation, offset_m):
    """Keep controller frames untouched; compensate the local tool tip offset."""
    tip = np.asarray(tip_position, dtype=float)
    pose = {"position": tip.tolist(), "orientation": list(orientation)}
    displacement = np.asarray(tool_point({**pose, "position": [0, 0, 0]}, offset_m))
    return {"position": (tip - displacement).tolist(), "orientation": list(orientation)}


def rotate_orientation(orientation, rotation_vector, *, frame="base"):
    """Apply an axis-angle increment in radians to an xyzw orientation."""
    pose_matrix({"position": [0, 0, 0], "orientation": orientation})
    vector = np.asarray(rotation_vector, dtype=float)
    if vector.shape != (3,) or not np.isfinite(vector).all() or frame not in ("base", "tool"):
        raise ValueError("finite rotation vector and base/tool frame required")
    angle = float(np.linalg.norm(vector))
    delta = np.r_[vector * (np.sin(angle / 2) / angle if angle else 0.5), np.cos(angle / 2)]
    a, b = (delta, np.asarray(orientation)) if frame == "base" else (np.asarray(orientation), delta)
    result = np.r_[
        a[3] * b[:3] + b[3] * a[:3] + np.cross(a[:3], b[:3]), a[3] * b[3] - a[:3] @ b[:3]
    ]
    return (result / np.linalg.norm(result)).tolist()


def fit_pivot(poses, max_error_m=0.001):
    """Tip held at one fixed point while the existing TCP is rotated by hand.

    Fits a translation relative to the *current* controller TCP, not its URDF flange.
    At least four orientations spanning the rotation axes are required.
    """
    if len(poses) < 4 or not np.isfinite(max_error_m) or max_error_m <= 0:
        raise ValueError("four or more poses and a positive tolerance are required")
    matrices = [pose_matrix(pose) for pose in poses]
    a = np.vstack([np.c_[m[:3, :3], -np.eye(3)] for m in matrices])
    b = np.concatenate([-m[:3, 3] for m in matrices])
    solution, _, rank, singular = np.linalg.lstsq(a, b, rcond=None)
    if rank != 6 or singular[0] / singular[-1] > 1000:
        raise ValueError("insufficient orientation diversity for pivot calibration")
    errors = np.linalg.norm((a @ solution - b).reshape(-1, 3), axis=1)
    if errors.max() > max_error_m:
        details = ", ".join(
            f"{index + 1}: {error * 1000:.3f}" for index, error in enumerate(errors)
        )
        raise ValueError(
            f"TCP 标定最大残差 {errors.max() * 1000:.3f} mm 超过容差 "
            f"{max_error_m * 1000:.3f} mm；逐点误差 (mm) [{details}]。请保持吸盘尖端固定后重采。"
        )
    return {
        "offset_m": solution[:3].tolist(),
        "pivot_m": solution[3:].tolist(),
        "fit_max_error_m": float(errors.max()),
        "fit_rms_m": float(np.sqrt(np.mean(errors**2))),
        "fit_count": len(poses),
        "point_errors_m": errors.tolist(),
        "tolerance_m": max_error_m,
        "source": "pivot_correspondences",
    }


def validate_pivot(calibration, poses, max_error_m):
    if len(poses) < 2 or not np.isfinite(max_error_m) or max_error_m <= 0:
        raise ValueError("at least two independently collected poses are required")
    errors = [
        np.linalg.norm(np.asarray(tool_point(p, calibration["offset_m"])) - calibration["pivot_m"])
        for p in poses
    ]
    return {
        "passed": bool(max(errors) <= max_error_m),
        "errors_m": list(map(float, errors)),
        "max_error_m": float(max(errors)),
        "tolerance_m": float(max_error_m),
    }
