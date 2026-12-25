"""Robot-independent verification checks over declared controller observations."""

import math
import time

from robot_application_toolkit.motion_planning import matrix_pose

from .recipe import PHASES
from .ros_sequence import checked_pose, mounting_pose


def identity(state):
    return {
        key: state.get(key)
        for key in (
            "instance_id",
            "frames",
            "joint_names",
            "feedback_generation",
            "takeover_generation",
            "settings_revision",
        )
    }


def healthy(state, *, idle=False, released=False):
    # The driver owns device-specific freshness, limits and duplicate-packet
    # handling. Here we verify delivery and its reported interlock outcome.
    reasons = []
    if state.get("backend") != "hardware":
        reasons.append(f"所选设备不是硬件控制器（backend={state.get('backend')}）")
    if not state.get("connected"):
        reasons.append("控制器未连接")
    reasons.extend(str(error) for error in state.get("errors", []))
    if state.get("mode") == "fault":
        reasons.append("控制器处于故障状态")
    stamp = state.get("timestamp")
    age = time.time() - stamp if type(stamp) in (int, float) else float("nan")
    if not 0 <= age < 0.4:
        reasons.append(f"ROS 状态年龄 {age:.3f} s，不在有效范围 [0, 0.400) s")
    for flag, label in (
        (state.get("stop_unconfirmed"), "停止尚未确认"),
        (state.get("recovery_required"), "控制器要求恢复"),
        (state.get("freedrive", {}).get("active"), "自由拖动仍激活"),
        (state.get("physical_teach", {}).get("active"), "物理示教仍激活"),
        *((state.get(k), f"{k} 状态仍激活") for k in ("drag", "jog", "paused", "streaming")),
    ):
        if flag:
            reasons.append(label)
    if reasons:
        raise RuntimeError("机器人状态不健康：" + "；".join(reasons))
    motion = state.get("motion") or {}
    if idle and (
        state.get("mode") not in ("idle", "disabled") or motion.get("status") == "running"
    ):
        raise RuntimeError("请先结束当前运动，再预览特征点路径")
    graph = state.get("ros2_control", {})
    if released and any(graph.get(k, True) for k in ("armed", "claimed", "stopping")):
        detail = ", ".join(
            f"{k}={graph.get(k, '未提供')}" for k in ("armed", "claimed", "stopping")
        )
        raise RuntimeError("机器人保持及控制权释放尚未确认：" + detail)
    return state


def near(actual, expected, tolerances):
    return len(actual) == len(expected) == len(tolerances) and all(
        type(v) in (int, float)
        and math.isfinite(v)
        and type(t) in (int, float)
        and math.isfinite(t)
        and t > 0
        and abs(v - w) <= t
        for v, w, t in zip(actual, expected, tolerances)
    )


def capabilities(info):
    profile = info.get("moveit_sequence")
    if not isinstance(profile, dict) or profile.get("evidence_schema") != 1:
        raise ValueError("控制器未提供标准 MoveIt sequence 及逐段实测证据接口")
    result = {}
    for key, output in (
        ("velocity_scale", "limits"),
        ("acceleration_scale", "acceleration_limits"),
    ):
        bounds = profile[key]
        if len(bounds) != 2 or not 0 < bounds[0] <= bounds[1] <= 1:
            raise ValueError("无效的控制器倍率声明")
        result[output] = dict.fromkeys(PHASES, math.floor(bounds[1] * 100))
    return profile, dict(
        result,
        sources={"标准路径规划": math.floor(profile["velocity_scale"][1] * 100)},
        advertised=True,
    )


def tool_pose(state, definition, profile):
    if state["frames"]["tcp"]["mount_frame"] != profile["link"]:
        raise ValueError("控制器安装法兰与 sequence 约束 link 不一致")
    field = profile.get("start_pose_field", "tcp_pose")
    if field not in ("tcp_pose", "kinematic_tcp_pose") or not state.get(field):
        raise ValueError("控制器缺少声明的关节样本对应 TCP 位姿")
    mount = mounting_pose(state[field], state["frames"]["tool"])
    return mount, matrix_pose(checked_pose(mount) @ checked_pose(definition))


def stationary(client, profile, job, *, require_enabled=True):
    deadline = time.monotonic() + 4
    first, since = None, None
    while time.monotonic() < deadline:
        job.check()
        current = healthy(client.query_state(), idle=True)
        if require_enabled and not current["enabled"]:
            raise RuntimeError("机器人尚未使能；预检不会自动使能")
        # A repeated device packet is neither a fault nor stationary evidence.
        if current.get("feedback_frozen"):
            first, since = None, None
        elif (
            first is None
            or identity(current) != identity(first)
            or not near(current["positions"], first["positions"], profile["start_tolerances"])
        ):
            first, since = current, time.monotonic()
        elif time.monotonic() - since >= 0.2:
            return current
        time.sleep(0.025)
    raise RuntimeError("未观测到稳定起点，请等待机器人静止后重试")
