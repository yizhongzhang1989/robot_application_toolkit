"""Compile frozen feature visits into standard, robot-independent MoveIt requests.

No robot model or IK is imported. The controller supplies the mounting-link pose
and planning capabilities; the task supplies its calibrated tool and geometry.
"""

import math
from dataclasses import dataclass, replace

import numpy as np
from robot_application_toolkit.motion_planning import matrix_pose, pose_matrix
from robot_application_toolkit.motion_sequence import CartesianSegment, CartesianSequence
from scipy.spatial.transform import Rotation


def checked_pose(value):
    checked = CartesianSegment(tuple(value["position"]), tuple(value["orientation"]), 1.0, 1.0)
    return pose_matrix(dict(position=checked.position, orientation=checked.orientation))


def mounting_pose(tcp_pose, active_tool):
    """Recover the mount pose from controller-computed TCP FK and its bound tool."""
    return matrix_pose(checked_pose(tcp_pose) @ np.linalg.inv(checked_pose(active_tool)))


@dataclass(frozen=True)
class CompiledSequence:
    request: CartesianSequence
    step_groups: tuple
    initial_steps: tuple


def compile_sequence(profile, joint_names, start_positions, mount, tool, steps):
    if not steps:
        raise ValueError("No frozen feature visits")
    tool_transform = checked_pose(tool)
    initial = checked_pose(mount) @ tool_transform
    previous_p = initial[:3, 3]
    previous_r = Rotation.from_matrix(initial[:3, :3])
    tool_rotation = Rotation.from_matrix(tool_transform[:3, :3])
    items, groups, initial_steps, blends, chords = [], [], [], [], []
    for index, step in enumerate(steps):
        # CartesianSegment validates the full finite, normalized pose and rates.
        primitive = {"MovL": "LIN", "Arc": "CIRC"}.get(step.get("interpolation", "MovL"))
        if primitive not in profile.get("planners", []):
            raise ValueError(
                f"第 {index + 1} 步请求 {primitive}，控制器仅支持 {profile.get('planners', [])}"
            )
        if any(
            type(step[k]) is not int or not 1 <= step[k] <= 100 for k in ("speed", "acceleration")
        ):
            raise ValueError(
                "Each phase requires integer speed and acceleration percentages in 1..100"
            )
        item = CartesianSegment(
            tuple(step["tcp_m"]),
            tuple(step["orientation"]),
            step["speed"] / 100,
            step["acceleration"] / 100,
            via=tuple(step["via_m"]) if primitive == "CIRC" else None,
        )
        orientation = Rotation.from_quat(item.orientation)
        item = replace(
            item, orientation=tuple((orientation * tool_rotation.inv()).as_quat().tolist())
        )
        cp = step.get("cp", 0)
        if type(cp) is not int or cp not in (0, 100):
            raise ValueError("Frozen route has an unsupported transition marker")
        chord = math.dist(previous_p, item.position)
        rotation = (previous_r.inv() * orientation).magnitude()
        if chord < 1e-10 and rotation < 1e-10:
            if primitive == "CIRC":
                raise ValueError("A circular segment cannot be reduced to a zero-length visit")
            # A final return already reached by the last lift needs no second
            # zero-length command. Its visit identity shares that observation.
            (groups[-1] if groups else initial_steps).append(index)
            if groups and cp == 0:
                blends[-1] = False
            continue
        for scale, key in (
            (item.velocity_scale, "velocity_scale"),
            (item.acceleration_scale, "acceleration_scale"),
        ):
            bounds = profile.get(key)
            if (
                not isinstance(bounds, list)
                or len(bounds) != 2
                or any(type(v) not in (int, float) or not math.isfinite(v) for v in bounds)
                or not 0 < bounds[0] <= scale <= bounds[1] <= 1
            ):
                raise ValueError(
                    f"第 {index + 1} 步（{step.get('phase')}）{key} rate={scale * 100:g}%，"
                    f"超出控制器声明范围 {bounds}（比例 0–1）"
                )
            resolution = profile.get("scale_resolution")
            if resolution and not math.isclose(
                scale / resolution, round(scale / resolution), abs_tol=1e-8
            ):
                raise ValueError(
                    f"第 {index + 1} 步 {key}={scale * 100:g}%，"
                    f"不符合控制器倍率步长 {resolution * 100:g}%"
                )
        if cp and profile.get("blending") not in ("tangent_only", "radius"):
            raise ValueError(
                f"第 {index + 1} 步要求连续连接，控制器仅声明 {profile.get('blending')}"
            )
        items.append(item)
        groups.append([index])
        blends.append(bool(cp))
        chords.append(chord)
        previous_p, previous_r = item.position, orientation
    low, high = profile.get("min_items"), profile.get("max_items")
    if type(low) is not int or type(high) is not int or not 1 <= low <= len(items) <= high:
        raise ValueError(
            f"路径共 {len(items)} 段，控制器 capacity 为 {low}–{high} 段；"
            "请减少本轮特征点或选择支持该容量的控制器"
        )
    if blends[-1]:
        raise ValueError("The final return must be an exact stop")
    if len(items) == 1:
        primitive = "CIRC" if items[0].via is not None else "LIN"
        if primitive not in profile.get("single_item_planners", profile["planners"]):
            raise ValueError(f"控制器不支持单段 {primitive}；请核对其单段路径能力")
    for index, blend in enumerate(blends):
        if blend:
            # The old geometric route's 0/100 marker is only a stop/tangent flag.
            # Construct a real non-overlapping length, never reinterpret CP as m.
            radius = min(chords[index], chords[index + 1]) * 0.1
            if radius <= 0:
                raise ValueError("Blending requires a nonzero translational path")
            items[index] = replace(items[index], blend_radius=radius)
    request = CartesianSequence(
        profile["group"],
        profile["base_frame"],
        profile["link"],
        tuple(joint_names),
        tuple(start_positions),
        tuple(items),
        target_offset=tuple(tool_transform[:3, 3].tolist()),
        pipeline=profile["pipeline"],
    )
    return CompiledSequence(request, tuple(map(tuple, groups)), tuple(initial_steps))
