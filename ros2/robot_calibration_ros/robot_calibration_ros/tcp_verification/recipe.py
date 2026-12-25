"""Requested phase rates, controller capabilities and measured feedback stay distinct."""

import json
import math
from dataclasses import dataclass, field
from pathlib import Path

from robot_application_toolkit.sequence_capabilities import describe_profile
from robot_runtime_common.calibration_catalog import identifier, setup_name

PHASES = {
    "traverse": ("水平转移", 5),
    "approach": ("接近目标", 3),
    "lift": ("垂直抬升", 4),
    "return": ("返回起点", 5),
}
DEFAULT_ACCELERATIONS = dict(traverse=5, approach=3, lift=5, **{"return": 5})
DEFAULTS = dict(
    robot="robot",
    camera="camera",
    wrist="monitor",
    tool="tool",
    setup="setup_1",
    pattern=None,
    point_distance_mm=0.0,
    path_mode="straight",
    speeds={k: v[1] for k, v in PHASES.items()},
    accelerations=DEFAULT_ACCELERATIONS.copy(),
)


def _phase_rates(values, label, include_probe):
    phases = set(PHASES) | ({"probe"} if include_probe else set())
    if (
        not isinstance(values, dict)
        or values.keys() != phases
        or any(type(v) is not int or not 1 <= v <= 100 for v in values.values())
    ):
        raise ValueError(f"每个阶段必须设置 1–100 的整数{label}百分比")
    return values.copy()


def validate_speeds(speeds, *, include_probe=False):
    return _phase_rates(speeds, "速度", include_probe)


def step_speed(speeds, phase):
    return speeds[{"probe_limit": "probe", "position": "approach"}.get(phase, phase)]


def validate_accelerations(values, *, include_probe=False):
    return _phase_rates(values, "加速度", include_probe)


def point_distance(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError("特征点距离必须为有限数值，单位 mm；正数在上方，负数在下方")
    return float(value)


def recipe(data):
    if isinstance(data, dict) and "pattern" not in data:
        data = dict(data, pattern=None)
    if isinstance(data, dict) and "path_mode" not in data:
        data = dict(data, path_mode="straight")
    if isinstance(data, dict) and "accelerations" not in data:
        data = dict(data, accelerations=DEFAULT_ACCELERATIONS.copy())
    if not isinstance(data, dict) or data.keys() != DEFAULTS.keys():
        raise ValueError("请核对设备、特征点距离及阶段速度和加速度")
    if data["path_mode"] not in ("straight", "rounded"):
        raise ValueError("请选择三段直线或连续曲线")
    pattern = data["pattern"]
    if pattern is not None and (
        not isinstance(pattern, dict)
        or not isinstance(pattern.get("pattern_id"), str)
        or not isinstance(pattern.get("parameters"), dict)
    ):
        raise ValueError("请选择标定板或提供包含 pattern_id、parameters 的标定板 JSON")
    pattern = json.loads(json.dumps(pattern, allow_nan=False))
    result = {k: identifier(data[k]) for k in ("robot", "camera", "wrist", "tool")}
    if len({result[k] for k in ("robot", "camera", "wrist")}) != 3:
        raise ValueError("机器人和两台相机的标识必须不同")
    return dict(
        result,
        setup=setup_name(data["setup"]),
        pattern=pattern,
        path_mode=data["path_mode"],
        point_distance_mm=point_distance(data["point_distance_mm"]),
        speeds=validate_speeds(data["speeds"]),
        accelerations=validate_accelerations(data["accelerations"]),
    )


def _percent(value):
    if type(value) is not int or not 1 <= value <= 100:
        raise ValueError("控制器未提供有效的倍率范围")
    return value


def rate_profile(info):
    """Optional controller hints for display. The path preview decides acceptance."""
    policy = info.get("speed_policy")
    if policy is not None and not isinstance(policy, dict):
        raise ValueError("控制器速度声明格式无效")
    policy = policy or {}
    sources = {}
    if "max_speed_percent" in policy:
        sources["控制器运行阶段"] = _percent(policy["max_speed_percent"])
    path = info.get("linear_path_limits")
    if path is not None:
        if not isinstance(path, dict):
            raise ValueError("控制器连续直线能力格式无效")
        sources["连续直线"] = _percent(path.get("max_speed_l"))
    if "unqualified_path_max" in policy:
        sources["普通路径"] = _percent(policy["unqualified_path_max"])
    limits = {k: min(sources.values()) for k in PHASES} if sources else {}
    declared = path or {}
    acc_max = declared.get("max_acc_l")
    selectable = declared.get("acc_l_selectable", False)
    if type(selectable) is not bool:
        raise ValueError("控制器加速度能力声明必须为布尔值")
    accelerations = {k: _percent(acc_max) for k in PHASES} if selectable else {}
    return dict(
        limits=limits, acceleration_limits=accelerations, sources=sources, advertised=bool(sources)
    )


@dataclass
class Preview:
    plan: dict
    folder: Path
    limits: dict
    acceleration_limits: dict = field(default_factory=dict)

    def public(self):
        p = self.plan
        ref = p["board"]["reference"]
        rows = [
            dict(
                index=s["index"],
                xyz=[round(x * 1000, 3) for x in ref["xyz"][s["index"]]],
                target_xyz=[round(x * 1000, 3) for x in s["tcp_m"]],
            )
            for s in p["steps"]
            if s["phase"] in ("position", "probe_limit")
        ]
        mode = p["board"].get("path_mode", "straight")
        start = p["start_tcp_m"]
        if mode == "rounded":
            from .rounded import sampled_route

            path = sampled_route(start, p["steps"])
        else:
            path = [start] + [s["tcp_m"] for s in p["steps"]]
        return dict(
            capabilities=describe_profile(p["sequence_profile"])
            if "sequence_profile" in p
            else None,
            path_mode=mode,
            path_m=path,
            points=rows,
            point_distance_mm=p["board"].get("point_distance_mm", 0.0),
            legs=len(p["steps"]),
            limits=self.limits,
            acceleration_limits=self.acceleration_limits,
            blockers=p["blockers"],
            version=p["calibration"]["version"],
            pattern=p["board"].get("pattern"),
            correspondence=ref.get("observation", {}).get("native_identity", {}).get("kind"),
            tilt=round(p["board"]["tilt_deg"], 3),
            rms=ref.get("pose", {}).get("reprojection_rms_px"),
            source=self.folder.name,
        )
