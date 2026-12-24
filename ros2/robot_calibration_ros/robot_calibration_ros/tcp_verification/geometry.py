"""Robot-independent, constant-orientation Cartesian feature visits (SI units)."""

import math

from .recipe import point_distance, step_speed, validate_accelerations, validate_speeds


def cartesian_route(board, home, orientation):
    """Freeze feature IDs, signed base-Z distance and phase rates before execution.

    The adapter must solve/validate every pose, including the return, against its
    actual model, tool and controller. This function does not establish reachability.
    """
    if len(home) != 3 or not all(math.isfinite(v) for v in home):
        raise ValueError("Invalid initial TCP position")
    if len(orientation) != 4 or not math.isclose(sum(v * v for v in orientation), 1, abs_tol=1e-6):
        raise ValueError("Expected a normalized TCP quaternion (xyzw)")
    speeds = validate_speeds(board["visit_speeds"])
    accelerations = validate_accelerations(board["visit_accelerations"])
    distance = point_distance(board.get("point_distance_mm", 0)) / 1000
    targets = board["targets"]
    if not targets or len({p["index"] for p in targets}) != len(targets):
        raise ValueError("Missing or repeated corner")
    for target in targets:
        p = target["point_m"]
        if len(p) != 3 or not all(math.isfinite(v) for v in p):
            raise ValueError("Invalid feature position")
    if home[2] - max(p[2] for p in board["reference"]["xyz"]) < 0.010:
        raise ValueError("Initial TCP height lacks clearance over the highest board point")
    if home[2] <= max(p["point_m"][2] + distance for p in targets):
        raise ValueError("Initial transfer height must be above every offset target")
    remaining, previous, steps = targets.copy(), list(home), []

    def append(phase, point, index):
        steps.append(
            dict(
                phase=phase,
                index=index,
                tcp_m=list(point),
                orientation=list(orientation),
                speed=step_speed(speeds, phase),
                acceleration=step_speed(accelerations, phase),
            )
        )

    while remaining:
        target = min(
            remaining, key=lambda t: (math.dist(previous[:2], t["point_m"][:2]), t["index"])
        )
        remaining.remove(target)
        i, (x, y, z) = target["index"], target["point_m"]
        high = [x, y, home[2]]
        if math.dist(previous[:2], high[:2]) > 1e-7:
            append("traverse", high, i)
        append("position", [x, y, z + distance], i)
        append("lift", high, i)
        previous = high
    append("return", home, None)
    return steps
