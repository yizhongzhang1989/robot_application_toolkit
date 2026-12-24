"""Checks shared by the M1 runner and the offline five-round evidence reader."""

import math

from dobot_control import linear, model, point, wide
from robot_runtime_common.tcp_catalog import digest

from .scara_board import MIN_ACC_L, MIN_SPEED_L, PROBE_SPEED, rate_target, tip_position


def round_count(plan):
    if "rounds" in plan and "contact_rounds" in plan:
        raise ValueError("Ambiguous round count")
    count = plan.get("rounds", plan.get("contact_rounds", 1))
    if type(count) is not int or not 1 <= count <= 5:
        raise ValueError("Expected 1..5 position or contact rounds")
    if plan["position_only"] and "contact_rounds" in plan and count != 1:
        raise ValueError("Position observations cannot use contact rounds")
    return count


def reviewed_target(plan):
    target = plan.get("target_rates")
    if not isinstance(target, dict) or target != rate_target(
        target.get("speed_l"), target.get("acc_l")
    ):
        raise ValueError("Missing strict SpeedL/AccL target")
    if plan["position_only"] and (
        plan["line_speed"] != target["speed_l"]
        or plan["line_acceleration"] != target["acc_l"]
        or any(
            s["speed"] != target["speed_l"] or s.get("acceleration") != target["acc_l"]
            for s in plan["steps"]
        )
    ):
        raise ValueError("Route differs from the sealed SpeedL/AccL target")
    if any(s["speed"] < target["speed_l"] for s in plan["steps"]):
        raise ValueError("Reviewed SpeedL below the requested rate")
    return target


def rate_blockers(info, position_only, target=None, *, loopback=False):
    target = rate_target() if target is None else target
    speed, acc = target["speed_l"], target["acc_l"]
    if position_only:
        if "linear_path" not in info.get("capabilities", []):
            return ["控制器未声明 linear_path"]
        issues = path_limit_issues(info.get("linear_path_limits"), target, loopback=loopback)
        if "linear_path_rate_envelope" not in info["capabilities"]:
            issues.append("控制器未声明 linear_path_rate_envelope")
        if "linear_path_rates" not in info["capabilities"]:
            issues.append("控制器未声明 linear_path_rates，无法核对逐段实测倍率")
        return issues
    problems = []
    limit = (info.get("point_limits") or {}).get("max_linear_speed")
    if type(limit) is not int or limit < speed:
        problems.append(f"控制器 MovL 速度上限 {limit}%，要求 SpeedL ≥ {speed}%")
    down_acc = wide.NEGATIVE[2][1]
    if PROBE_SPEED < speed or down_acc < acc:
        problems.append(f"有界下探 SpeedL={PROBE_SPEED}%、AccL={down_acc}%，低于 {speed}% / {acc}%")
    return problems


def _distance_range(rule):
    bounds = rule.get("qualified_distance_mm")
    if (
        not isinstance(bounds, list)
        or len(bounds) != 2
        or not all(type(v) in (float, int) and math.isfinite(v) for v in bounds)
        or not 0 < bounds[0] < bounds[1]
    ):
        raise ValueError("Invalid qualified_distance_mm")
    return bounds


def _allowed_pair(rule, speed, acc):
    pairs = rule.get("allowed_pairs")
    return (
        type(speed) is int
        and type(acc) is int
        and isinstance(pairs, list)
        and any(
            isinstance(p, list) and p == [speed, acc] and all(type(v) is int for v in p)
            for p in pairs
        )
    )


def path_limit_issues(limits, target, *, loopback=False):
    speed, acc = target["speed_l"], target["acc_l"]
    if not isinstance(limits, dict):
        return ["缺少 linear_path_limits，旧版只能做低速到位观察"]
    if (
        limits.get("ratio_feedback") != "30004_mode7_v1"
        or limits.get("cp") != 0
        or limits.get("acc_l_selectable") is not True
        or limits.get("acceleration_mode") != "qualified_pairs"
        or limits.get("required_speed_scaling") != 100
    ):
        return [
            f"控制器不支持已验证的 SpeedL/AccL 组合；当前路径速度上限 {limits.get('max_speed_l')}%"
        ]
    scope = "loopback_only" if loopback else "hardware"
    if limits.get("scope") != scope:
        return [f"倍率授权范围 {limits.get('scope')} 不适用于 {scope}"]
    if not all(
        isinstance(limits.get(k), str) and limits[k]
        for k in ("profile_id", "device_id", "firmware", "workspace_revision", "model_sha256")
    ):
        return ["倍率授权缺少部署身份"]
    issues = []
    for direction in ("horizontal", "down", "up"):
        rules = limits.get("direction_limits")
        rule = rules.get(direction) if isinstance(rules, dict) else None
        if not isinstance(rule, dict):
            issues.append(f"{direction} 缺少倍率和行程范围")
            continue
        try:
            _distance_range(rule)
        except ValueError:
            issues.append(f"{direction} 缺少有效的 qualified_distance_mm")
        if (
            not _allowed_pair(rule, speed, acc)
            or type(rule.get("max_speed_l")) is not int
            or type(rule.get("max_acc_l")) is not int
            or speed > rule["max_speed_l"]
            or acc > rule["max_acc_l"]
        ):
            issues.append(f"{direction} 未批准 SpeedL={speed}% / AccL={acc}% 组合")
    return issues


def lines_for(steps):
    # Only qualified paths carry the explicit acceleration; low-speed observations
    # retain the original two-field wire format.
    lines = []
    for step in steps:
        line = dict(positions=step["positions"], speed=step["speed"])
        if step["speed"] > 5 or "acceleration" in step:
            rate_target(step["speed"], step.get("acceleration"))
            line["acceleration"] = step["acceleration"]
        lines.append(line)
    return lines


def check_ratios(steps, limits, ratios, *, start):
    """Bind every planned ratio to its direction, inclusive of the final return."""
    if not isinstance(limits, dict) or not isinstance(ratios, list) or len(ratios) != len(steps):
        raise ValueError("Missing linear_path_limits or incomplete planned_ratios")
    if not (
        type(limits.get("min_legs")) is int
        and type(limits.get("max_legs")) is int
        and limits["min_legs"] <= len(steps) <= limits["max_legs"]
    ):
        raise ValueError("Invalid linear path length limits")
    previous = start
    for number, (step, ratio) in enumerate(zip(steps, ratios, strict=True), 1):
        direction = {"position": "down", "lift": "up"}.get(step["phase"], "horizontal")
        high = step["speed"] > 5 or "acceleration" in step
        if high:
            rate_target(step["speed"], step.get("acceleration"))
            if (
                limits.get("acceleration_mode") != "qualified_pairs"
                or limits.get("acc_l_selectable") is not True
            ):
                raise ValueError("No qualified SpeedL/AccL envelope")
            lo, hi = _distance_range(limits["direction_limits"][direction])
            distance = 1000 * math.dist(
                linear.flange(previous)[:3], linear.flange(step["positions"])[:3]
            )
            if not lo <= distance <= hi:
                raise ValueError(
                    f"Leg {number}: {direction} {distance:.4f} mm outside qualified_distance_mm [{lo}, {hi}]"
                )
        previous = step["positions"]
        if limits.get("acceleration_mode") == "qualified_pairs":
            rule = limits["direction_limits"][direction]
            acc = step.get("acceleration", ratio.get("acc_l") if isinstance(ratio, dict) else None)
            if not _allowed_pair(rule, step["speed"], acc):
                raise ValueError("Unqualified directional SpeedL/AccL pair")
        else:
            acc = limits.get("acc_l_" + direction)
        if (
            not isinstance(ratio, dict)
            or type(acc) is not int
            or not 1 <= acc <= 100
            or ratio.get("cp") != 0
            or ratio.get("speed_l") != step["speed"]
            or ratio.get("acc_l") != acc
            or acc < step.get("acceleration", 1)
            or not limits["min_speed_l"] <= step["speed"] <= limits["max_speed_l"]
        ):
            raise ValueError("Controller planned_ratios differ from the reviewed SpeedL/AccL")


def observed_line(sample, ratio, controller_identity, motion_id, number, previous_ms):
    """Match a native mode-7 observation to this motion, leg and feedback epoch."""
    data = sample.get("measured_speeds")
    if not isinstance(data, dict):
        return False
    return (
        sample.get("motion_id") == motion_id
        and type(sample.get("segment")) is int
        and sample["segment"] == number
        and sample.get("controller_instance") == controller_identity[0]
        and sample.get("feedback_generation") == controller_identity[1]
        and sample.get("takeover_generation") == controller_identity[2]
        and data.get("source") == "30004"
        and data.get("override_seen") is True
        and type(data.get("samples")) is int
        and type(data.get("matching_samples")) is int
        and 0 < data["matching_samples"] <= data["samples"]
        and type(data.get("first_match_timestamp_ms")) is int
        and previous_ms < data["first_match_timestamp_ms"] <= sample["timestamp_ms"]
        and data.get("speed_scaling") == 100
        and data.get("speed_l") == ratio["speed_l"]
        and data.get("acc_l") == ratio["acc_l"]
    )


def preview_path(client, state, steps, limits=None, expected_ratios=None):
    lines = lines_for(steps)
    review = client.preview_lines(lines)
    if (
        not review.get("plan_id")
        or (limits is not None and review.get("rate_profile") != limits.get("profile_id"))
        or review["identity"] != list(point.identity(state))
        or digest(review["lines"]) != digest(lines)
        or review["interpolation"] != "MovL"
        or review.get("motion_authorized") is not False
        or not model.near(review["start"], state["positions"], model.REST_RANGE)
    ):
        raise RuntimeError("Controller line preview differs from the frozen path or start")
    if limits is not None or any("acceleration" in step for step in steps):
        check_ratios(steps, limits, review.get("planned_ratios"), start=review["start"])
        if expected_ratios is not None and expected_ratios != review["planned_ratios"]:
            raise RuntimeError("Controller changed the reviewed planned_ratios")
    return review


def observed_rates(stats, speed, acceleration):
    """An idle setting, a requested ratio, or joint evidence cannot establish MovL rates."""
    return (
        isinstance(stats, dict)
        and stats.get("source") == "30004"
        and stats.get("override_seen") is True
        and type(stats.get("samples")) is int
        and stats["samples"] > 0
        and type(speed) is int
        and MIN_SPEED_L <= speed <= 100
        and type(acceleration) is int
        and MIN_ACC_L <= acceleration <= 100
        and stats.get("speed_l") == speed
        and stats.get("acc_l") == acceleration
        and stats.get("speed_scaling") == 100
    )


def verified_rates(task, speed, target=None):
    if target is not None and (
        speed < target["speed_l"] or (task.get("acc_j") or 0) < target["acc_l"]
    ):
        return False
    return task.get("speed_j") == speed and observed_rates(
        task.get("measured_speeds"), speed, task.get("acc_j")
    )


def waypoint(sample, step, tool, previous_ms):
    stamp = sample["timestamp_ms"]
    actual = tip_position(model.vector(sample["positions"]), tool)
    if (
        type(stamp) is not int
        or stamp <= previous_ms
        or not model.near(sample["positions"], step["positions"])
        or not math.dist(actual, step["tcp_m"]) <= 0.0005
    ):
        raise RuntimeError("Path feedback did not confirm the reviewed waypoint")
    return actual


def path_receipt(receipt, server, used, *, kind="line_path"):
    mid = receipt.get("motion_id")
    task = receipt.get("motion") or {}
    if (
        receipt.get("status") != "accepted"
        or receipt.get("server_instance") != server
        or not isinstance(mid, str)
        or not mid
        or mid in used
        or task.get("id") != mid
        or task.get("kind") != kind
    ):
        raise RuntimeError(f"Invalid or repeated path admission: {receipt.get('error')}")
    return mid
