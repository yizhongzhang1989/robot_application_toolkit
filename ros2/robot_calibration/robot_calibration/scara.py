"""Frozen optical inputs for a yaw-only eye-in-hand session."""

import math

import numpy as np


def scara_parameters(mode, value):
    if mode != "scara_eye_in_hand":
        if value is not None:
            raise ValueError("SCARA parameters require scara_eye_in_hand mode")
        return None
    # These heights are in different frames. Never reinterpret an old camera
    # height as a board height when solving a saved session.
    height = "camera_z_m" if isinstance(value, dict) and "camera_z_m" in value else "board_z"
    keys = {
        height,
        "camera_matrix",
        "distortion_coefficients",
        "image_size",
        "datum_source",
        "estimated",
    }
    if not isinstance(value, dict) or set(value) != keys:
        raise ValueError("SCARA requires: " + ", ".join(sorted(keys)))
    z, source = value[height], value["datum_source"]
    if type(z) not in (int, float) or not math.isfinite(z):
        raise ValueError(f"SCARA {height} must be finite")
    if not isinstance(source, str) or not source.strip() or type(value["estimated"]) is not bool:
        raise ValueError("SCARA requires a datum source and an estimated flag")
    return dict(
        **{height: z},
        datum_source=source,
        estimated=value["estimated"],
        **optical_parameters(value),
    )


def optical_parameters(value):
    """Validate and normalize the optical fields independently of mounting geometry."""
    k = np.asarray(value["camera_matrix"], float)
    d = np.asarray(value["distortion_coefficients"], float)
    size = value["image_size"]
    if (
        k.shape != (3, 3)
        or not np.isfinite(k).all()
        or min(k[0, 0], k[1, 1]) <= 0
        or not np.allclose(k[2], [0, 0, 1])
        or k[0, 1] != 0
        or k[1, 0] != 0
        or d.ndim != 1
        or d.size not in (4, 5, 8, 12, 14)
        or not np.isfinite(d).all()
        or not isinstance(size, list)
        or len(size) != 2
        or any(type(n) is not int or n <= 0 for n in size)
    ):
        raise ValueError("Invalid SCARA camera intrinsics or image size")
    return dict(
        image_size=list(size),
        camera_matrix=k.tolist(),
        distortion_coefficients=d.tolist(),
    )
