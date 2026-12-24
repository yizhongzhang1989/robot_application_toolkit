"""Current coded-board observations and reviewed M1 Pro corner visits, in SI."""

import math

import numpy as np
from dobot_control import linear, model, point, wide
from robot_application_toolkit.tool_geometry import pose_matrix

from ...board import Board as Board
from ...recipe import (
    point_distance,
    step_speed,
    validate_accelerations,
    validate_speeds,
)

# The contact envelope is relative to each measured corner, never to a stored board Z.
APPROACH_M = 0.003
PROBE_STEP_M = 0.0002
PROBE_SPEED = 1
# Contract of the original positions/speed path protocol. This is not a UI preset.
ORDINARY_PATH_MAX = point.MAX_LINEAR_SPEED
MAX_OVERTRAVEL_M = 0.0004
MIN_CLEARANCE_M = 0.010
MAX_BOARD_SHIFT_M = 0.0005
MIN_SPEED_L = 50
MIN_ACC_L = 30


def tcp_offset(q, tool):
    return pose_matrix(model.fk(q))[:3, :3] @ np.asarray(tool, dtype=float)


def tip_position(q, tool):
    return (np.array(linear.flange(q)[:3]) + tcp_offset(q, tool)).tolist()


def rate_target(speed=MIN_SPEED_L, acceleration=MIN_ACC_L):
    """The station floor is independent of the controller's current upper limits."""
    if type(speed) is not int or not MIN_SPEED_L <= speed <= 100:
        raise ValueError(f"SpeedL must be an integer in {MIN_SPEED_L}..100%")
    if type(acceleration) is not int or not MIN_ACC_L <= acceleration <= 100:
        raise ValueError(f"AccL must be an integer in {MIN_ACC_L}..100%")
    return dict(speed_l=speed, acc_l=acceleration)


def route(board, start, tool, *, position_only=False, line_speed=None, line_acceleration=None):
    """Return every visible corner once, using constant yaw and vertical approaches."""
    # Keep the visit recipe with the frozen targets so independent replay can
    # reconstruct the exact per-phase requests without reading mutable settings.
    speeds = None
    accelerations = None
    if "visit_accelerations" in board:
        accelerations = validate_accelerations(
            board["visit_accelerations"], include_probe="probe" in board["visit_accelerations"]
        )
        if line_acceleration is not None:
            raise ValueError("Conflicting phase and uniform acceleration requests")
    if "visit_speeds" in board:
        speeds = validate_speeds(
            board["visit_speeds"], include_probe="probe" in board["visit_speeds"]
        )
        if line_speed is not None or line_acceleration is not None:
            raise ValueError("Conflicting phase and uniform rate requests")
    if line_acceleration is not None:
        if not position_only:
            raise ValueError("Strict line settings must not override the bounded probe recipe")
        rate_target(line_speed, line_acceleration)
    elif line_speed is not None and (
        not position_only or type(line_speed) is not int or not 1 <= line_speed <= ORDINARY_PATH_MAX
    ):
        raise ValueError(f"Continuous position visits allow SpeedL 1..{ORDINARY_PATH_MAX}% only")
    start = model.checked(start)
    tool = model.vector(tool, 3)
    home = tip_position(start, tool)
    distance = point_distance(board.get("point_distance_mm", 0.0)) / 1000
    if not position_only and distance:
        raise ValueError("Spring probing cannot be combined with a target distance")
    offset = tcp_offset(start, tool)
    yaw = linear.flange(start)[3]
    targets = board["targets"]
    if not targets or len({p["index"] for p in targets}) != len(targets):
        raise ValueError("Missing or repeated corner")
    if not 0 <= board["tilt_deg"] <= 5:
        raise ValueError("Tilt exceeds 5 degrees for the vertical nozzle")
    if home[2] - max(p[2] for p in board["reference"]["xyz"]) < MIN_CLEARANCE_M:
        raise ValueError("Initial TCP height lacks clearance over the highest board point")
    if position_only and home[2] <= max(p["point_m"][2] + distance for p in targets):
        raise ValueError("Initial transfer height must be above every offset target")
    if position_only and speeds is not None and accelerations is not None:
        from ...geometry import cartesian_route
        from ...rounded import rounded_route

        rounded = board.get("path_mode", "straight") == "rounded"
        steps = (rounded_route if rounded else cartesian_route)(
            board, home, model.fk(start)["orientation"]
        )
        previous = start
        for step in steps:
            pose = model.pose(*(np.asarray(step["tcp_m"]) - offset).tolist(), yaw)
            goal = model.ik(pose, previous)
            if step.get("interpolation") == "Arc":
                from dobot_control import curved

                via = model.ik(
                    model.pose(*(np.asarray(step["via_m"]) - offset).tolist(), yaw), previous
                )
                step["via_positions"] = via
                line = curved.arc_plan(previous, via, goal, wide.MODEL_WORKSPACE)
            else:
                line = linear.plan(previous, goal, wide.MODEL_WORKSPACE)
            if (
                abs(line.end[3] - yaw) > 1e-6
                or math.dist(tip_position(goal, tool), step["tcp_m"]) > 1e-7
            ):
                raise ValueError("TCP offset, yaw or inverse kinematics mismatch")
            step["positions"] = goal
            del step["orientation"]
            previous = goal
        if not model.near(previous, start, [1e-7] * 4):
            raise ValueError("Return would change elbow or wrist revolution")
        if rounded:
            steps[0]["path_start_positions"] = list(start)
        return steps
    # Short deterministic visits; ties use the toolkit's immutable corner index.
    remaining = targets.copy()
    previous = start
    steps = []

    def waypoint(phase, tip, index, speed):
        nonlocal previous
        if speeds is not None:
            speed = step_speed(speeds, phase)
        pose = model.pose(*(np.asarray(tip) - offset).tolist(), yaw)
        goal = model.ik(pose, previous)
        line = linear.plan(previous, goal, wide.MODEL_WORKSPACE)
        if abs(line.end[3] - yaw) > 1e-6 or math.dist(tip_position(goal, tool), tip) > 1e-7:
            raise ValueError("TCP offset, yaw or inverse kinematics mismatch")
        steps.append(
            dict(phase=phase, index=index, tcp_m=tip, positions=goal, speed=line_speed or speed)
        )
        if line_acceleration is not None:
            steps[-1]["acceleration"] = line_acceleration
        elif accelerations is not None:
            steps[-1]["acceleration"] = step_speed(accelerations, phase)
        previous = goal

    while remaining:
        position = tip_position(previous, tool)
        target = min(
            remaining, key=lambda t: (math.dist(position[:2], t["point_m"][:2]), t["index"])
        )
        remaining.remove(target)
        i = target["index"]
        x, y, z = target["point_m"]
        high = [x, y, home[2]]
        if not position_only or math.dist(position[:2], high[:2]) > 1e-7:
            waypoint("traverse", high, i, 5)
        if position_only:
            waypoint("position", [x, y, z + distance], i, 3)
        else:
            waypoint("approach", [x, y, z + APPROACH_M], i, 3)
            # This is a hard floor for bounded probing, not a blind motion goal.
            waypoint("probe_limit", [x, y, z - MAX_OVERTRAVEL_M], i, PROBE_SPEED)
        waypoint("lift", high, i, 4)
    waypoint("return", home, None, 5)
    if not model.near(steps[-1]["positions"], start, [1e-7] * 4):
        raise ValueError("Return would change elbow or wrist revolution")
    return steps
