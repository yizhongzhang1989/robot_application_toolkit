"""Bind the complete native curve preview and preserve measured waypoint evidence."""

import math

from dobot_control import curved, model, point, wide
from robot_runtime_common.tcp_catalog import digest

from .scara_board import tip_position


def segments_for(steps):
    result = []
    for step in steps:
        row = {k: step[k] for k in ("positions", "speed", "acceleration", "cp")}
        if step["interpolation"] == "Arc":
            row["via"] = step["via_positions"]
        elif step["interpolation"] != "MovL":
            raise ValueError("Unknown native curve primitive")
        result.append(row)
    return result


def preview(client, state, steps, limits, expected_ratios=None):
    if (limits or {}).get("protocol") != "native_curve_v1":
        raise ValueError("已加载控制器未声明 native_curve_v1")
    segments = segments_for(steps)
    start = model.checked(steps[0]["path_start_positions"])
    if not model.near(start, state["positions"], model.REST_RANGE):
        raise RuntimeError("机器人位置已离开冻结的曲线起点")
    moves = curved.plan(start, segments, wide.MODEL_WORKSPACE)
    expected = [dict(speed_l=x.speed, acc_l=x.acceleration, cp=x.cp) for x in moves]
    review = client.preview_curves(segments, start=start)
    if (
        not review.get("plan_id")
        or review.get("identity") != list(point.identity(state))
        or review.get("interpolation") != "native_curve_v1"
        or review.get("motion_authorized") is not False
        or digest(review.get("segments")) != digest(segments)
        or review["start"] != start
        or review.get("planned_ratios") != expected
        or (expected_ratios is not None and expected_ratios != expected)
    ):
        raise RuntimeError("连续曲线预检与冻结的起点、圆弧、倍率或过渡设置不符")
    return dict(review, lines=review["segments"])


def waypoint(sample, step, tool, previous_ms):
    # CP=100 joins are not commanded stops. Keep the closest real 30004
    # sample and its residual; do not report the nominal join as measured.
    q = model.vector(sample.get("positions"))
    stamp = sample.get("timestamp_ms")
    if type(stamp) not in (int, float) or not math.isfinite(stamp) or stamp < previous_ms:
        raise RuntimeError("Missing or out-of-order native curve observation")
    if step["cp"] == 0 and not model.near(q, step["positions"]):
        raise RuntimeError("没有观测到精确特征点或返回终点")
    distance = sample.get("distance_m")
    if (
        type(distance) not in (int, float)
        or not math.isfinite(distance)
        or not 0 <= distance <= 0.003
    ):
        raise RuntimeError("连续路径过渡点缺少附近实测反馈")
    return tip_position(q, tool)
