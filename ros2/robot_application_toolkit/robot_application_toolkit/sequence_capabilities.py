"""Explicit execution semantics alongside the standard MoveIt wire types.

These declarations describe a driver's implementation, not hardware permission.
Neither a pipeline name nor use of a ROS message proves a MoveIt planner is used.
"""

import copy
import math
import re

PLANNERS = {
    "driver_native_geometry": "驱动几何预检",
    "driver_joint_spline": "驱动关节样条规划",
    "moveit2_pilz": "MoveIt 2 / Pilz 规划",
}
EXECUTORS = {
    "native_command_queue": "控制箱原生运动队列",
    "follow_joint_trajectory": "FollowJointTrajectory 定时轨迹",
}


def _finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def sequence_endpoint(namespace, name):
    """Allow a bound relative endpoint or an explicitly declared absolute endpoint."""
    resolved = name if name.startswith("/") else namespace.rstrip("/") + "/" + name
    if not re.fullmatch(r"(/[A-Za-z_][A-Za-z_0-9]*)+", resolved):
        raise ValueError(f"无效的 ROS 序列接口名称：{resolved!r}")
    return resolved


def validate_profile(profile, joint_count):
    """Fail before image acquisition or motion when the required contract is absent."""
    if not isinstance(profile, dict) or profile.get("evidence_schema") != 1:
        raise ValueError("控制器未提供 MoveIt sequence 及逐段实测证据接口")

    def require(ok, reason):
        if not ok:
            raise ValueError("控制器序列能力不完整：" + reason)

    for key in ("planning_service", "sequence_action", "pipeline", "group", "base_frame", "link"):
        value = profile.get(key)
        require(isinstance(value, str) and bool(value.strip()), f"缺少 {key}")
    for key in ("planning_service", "sequence_action"):
        sequence_endpoint("/robot", profile[key])
    lo, hi = profile.get("min_items"), profile.get("max_items")
    require(type(lo) is int and type(hi) is int and 1 <= lo <= hi, "路径段数范围无效")
    for key in ("velocity_scale", "acceleration_scale"):
        values = profile.get(key)
        require(
            isinstance(values, list)
            and len(values) == 2
            and all(_finite(v) for v in values)
            and 0 < values[0] <= values[1] <= 1,
            f"{key} 必须声明有效的最小/最大倍率",
        )
    resolution = profile.get("scale_resolution")
    require(resolution is None or (_finite(resolution) and 0 < resolution <= 1), "倍率步长无效")
    tolerances = profile.get("start_tolerances")
    require(
        isinstance(tolerances, list)
        and type(joint_count) is int
        and joint_count > 0
        and len(tolerances) == joint_count
        and all(_finite(v) and v > 0 for v in tolerances),
        "起点容差必须对应每个已声明关节",
    )
    planners = profile.get("planners")
    require(
        isinstance(planners, list)
        and bool(planners)
        and all(isinstance(v, str) and v for v in planners)
        and len(set(planners)) == len(planners),
        "缺少有效的路径类型声明",
    )
    single = profile.get("single_item_planners", planners)
    require(
        isinstance(single, list)
        and all(p in planners for p in single)
        and (lo > 1 or bool(single)),
        "单段路径类型声明无效",
    )
    require(profile.get("blending") in ("none", "tangent_only", "radius"), "连接方式未声明")
    require(type(profile.get("collision_checked")) is bool, "碰撞检查能力未声明")
    basis = profile.get("rate_basis")
    require(
        isinstance(basis, dict)
        and all(isinstance(basis.get(k), str) and basis[k].strip() for k in ("source", "units")),
        "速度与加速度基准及单位未声明",
    )
    execution = profile.get("execution")
    require(isinstance(execution, dict), "未声明规划、执行与停止语义，请更新驱动")
    require(execution.get("planner") in PLANNERS, "未知规划实现")
    require(execution.get("controller") in EXECUTORS, "未知执行后端")
    timing = profile.get("planned_trajectory_timing")
    require(
        (execution["controller"] == "native_command_queue" and timing == "untimed_geometry")
        or (
            execution["controller"] == "follow_joint_trajectory"
            and timing in ("timed_joint_spline", "timed_joint_trajectory")
        ),
        "规划时间语义与执行后端不匹配",
    )
    for key, expected in (
        ("cancel", "goal_uuid"),
        ("completion", "hold_and_release"),
        ("producer_loss", "hold_and_release"),
    ):
        require(execution.get(key) == expected, f"{key} 未提供所需的 {expected} 语义")
    timeout = profile.get("producer_heartbeat_timeout_s")
    require(
        profile.get("producer_heartbeat") is True and _finite(timeout) and 0.1 <= timeout <= 10,
        "缺少有效的动作生产者心跳声明",
    )
    observation = profile.get("observation")
    require(isinstance(observation, dict), "实测反馈能力未声明")
    require(
        isinstance(observation.get("source"), str) and bool(observation["source"]),
        "实测反馈来源未声明",
    )
    require(observation.get("position") == "measured_joints_fk", "缺少关节实测及约束点位置证据")
    rates = observation.get("rates")
    require(isinstance(rates, list), "倍率反馈字段未声明（无此能力时应声明空列表）")
    for item in rates:
        require(
            isinstance(item, dict)
            and all(isinstance(item.get(k), str) and item[k] for k in ("key", "label", "unit")),
            "倍率反馈描述必须包含 key、label 和 unit",
        )
    require(len({r["key"] for r in rates}) == len(rates), "倍率反馈字段重复")
    return copy.deepcopy(profile)


def describe_profile(profile):
    """Product-facing facts, with no inference from the selected robot's name."""
    execution, observation = profile["execution"], profile["observation"]
    low, high = profile["min_items"], profile["max_items"]
    blending = {"none": "逐段到位", "tangent_only": "仅已相切路径连续通过", "radius": "圆角融合"}
    return dict(
        implementation=PLANNERS[execution["planner"]] + " → " + EXECUTORS[execution["controller"]],
        paths=" / ".join(profile["planners"]),
        capacity=f"{low}–{high} 段；"
        + (
            "支持单段 " + "/".join(profile.get("single_item_planners", profile["planners"]))
            if low == 1
            else f"单段不支持，至少 {low} 段"
        ),
        blending=blending[profile["blending"]],
        timing="固件决定运动时序"
        if profile["planned_trajectory_timing"] == "untimed_geometry"
        else "带时间的关节轨迹",
        collision="声明执行碰撞检查" if profile["collision_checked"] else "不执行碰撞检查",
        feedback=observation["source"]
        + "；"
        + (
            "、".join(r["label"] for r in observation["rates"])
            if observation["rates"]
            else "无固件倍率反馈，保留关节实测"
        ),
        stopping="按原动作 UUID 取消；结束或生产者失联时保持并释放；不自动续跑",
        rate_basis=profile["rate_basis"]["source"],
        rate_units=profile["rate_basis"]["units"],
    )


def observed_rates(profile, record):
    """Render only driver-normalized observations; never substitute requested rates."""
    declared = profile.get("observation", {})
    rates = record.get("observed_rates")
    if (
        not isinstance(rates, dict)
        or rates.get("source") != declared.get("source")
        or type(rates.get("samples")) is not int
        or rates["samples"] <= 0
        or not isinstance(rates.get("values"), dict)
    ):
        return []
    result = []
    for field in declared.get("rates", []):
        values = rates["values"].get(field["key"])
        if not isinstance(values, list) or not values or not all(_finite(v) for v in values):
            continue
        result.append(
            dict(
                field, values=sorted(set(values)), source=rates["source"], samples=rates["samples"]
            )
        )
    return result
