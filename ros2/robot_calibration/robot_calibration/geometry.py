"""Observation geometry shared by interactive calibration and capture adapters."""

import numpy as np
from industry_cv.geometry.rigid import pose_matrix
from scipy.spatial.transform import Rotation


def pose_distance(a, b):
    ma, mb = pose_matrix(a), pose_matrix(b)
    return float(np.linalg.norm(ma[:3, 3] - mb[:3, 3])), float(
        Rotation.from_matrix(ma[:3, :3].T @ mb[:3, :3]).magnitude()
    )


def board_displacement(a, b):
    """Median movement of identified corners between two independent frames."""
    if not a.get("found") or not b.get("found"):
        raise ValueError("board disappeared during capture")
    ia, ib = a["corner_indices"], b["corner_indices"]
    common = sorted(set(ia) & set(ib))
    if len(common) < 3 or len(set(ia)) != len(ia) or len(set(ib)) != len(ib):
        raise ValueError("insufficient or duplicate board identities")
    pa, pb = np.asarray(a["image_points"]), np.asarray(b["image_points"])
    if pa.shape != (len(ia), 2) or pb.shape != (len(ib), 2):
        raise ValueError("invalid board image coordinates")
    difference = np.asarray([pa[ia.index(i)] - pb[ib.index(i)] for i in common])
    if not np.isfinite(difference).all():
        raise ValueError("invalid board image coordinates")
    return float(np.median(np.linalg.norm(difference, axis=1)))
