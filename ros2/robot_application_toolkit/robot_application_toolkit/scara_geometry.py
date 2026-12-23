"""SI vector and yaw-only pose conventions shared by SCARA controllers and calibration."""

import math


def vector(x, n=4):
    if (
        not isinstance(x, (tuple, list))
        or len(x) != n
        or not all(type(v) in (int, float) and math.isfinite(v) for v in x)
    ):
        raise ValueError(f"expected {n} finite numbers")
    return list(x)


def pose(x, y, z, r):
    return dict(position=[x, y, z], orientation=[0.0, 0.0, math.sin(r / 2), math.cos(r / 2)])


def xyzr(p):
    if not isinstance(p, dict) or set(p) != {"position", "orientation"}:
        raise ValueError("expected position and orientation")
    x, y, z = vector(p["position"], 3)
    i, j, k, w = vector(p["orientation"])
    if abs(i) + abs(j) > 1e-7 or abs(k * k + w * w - 1) > 1e-6:
        raise ValueError("SCARA requires a unit yaw-only xyzw quaternion")
    return [x, y, z, 2 * math.atan2(k, w)]


def wrap(x):
    return math.atan2(math.sin(x), math.cos(x))
