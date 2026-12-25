"""Selected-tool Cartesian targets expressed as standard constrained-link requests.

Only rigid transforms belong here. Reachability, IK and path semantics are
validated by the provider, never by the dashboard or this request builder.
"""

import math

from scipy.spatial.transform import Rotation

from .motion_planning import matrix_pose, pose_matrix
from .motion_sequence import CartesianSegment, CartesianSequence
from .sequence_capabilities import validate_profile


def single_tcp_request(
    profile, names, start, target, tool, *, velocity, acceleration, reference=None, via=None
):
    profile = validate_profile(profile, len(names))
    primitive = "CIRC" if via is not None else "LIN"
    if profile["min_items"] != 1 or primitive not in profile.get(
        "single_item_planners", profile["planners"]
    ):
        raise ValueError(f"当前驱动未声明单段 {primitive} 能力")
    for key, value in (("velocity_scale", velocity), ("acceleration_scale", acceleration)):
        low, high = profile[key]
        if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
            raise ValueError(f"{key} 必须在 {low}–{high} 内，未自动限幅")
        step = profile.get("scale_resolution")
        if step and not math.isclose(value / step, round(value / step), abs_tol=1e-8):
            raise ValueError(f"{key} 不符合驱动声明的倍率步长 {step}")

    def base(pose):
        value = pose_matrix(pose)
        return (
            matrix_pose(pose_matrix(reference) @ value)
            if reference is not None
            else matrix_pose(value)
        )

    target = base(target)
    # The position constraint is the selected tool origin, while MoveIt's
    # orientation constraint describes the link bearing that offset.
    tool_rotation = Rotation.from_matrix(pose_matrix(tool)[:3, :3])
    orientation = Rotation.from_quat(target["orientation"]) * tool_rotation.inv()
    intermediate = None
    if via is not None:
        intermediate = base(via)
        if (
            Rotation.from_quat(intermediate["orientation"]).inv()
            * Rotation.from_quat(target["orientation"])
        ).magnitude() > 1e-8:
            raise ValueError("CIRC 中间点与终点的 TCP 姿态必须一致")
    segment = CartesianSegment(
        tuple(target["position"]),
        tuple(orientation.as_quat().tolist()),
        velocity,
        acceleration,
        via=tuple(intermediate["position"]) if intermediate else None,
    )
    return CartesianSequence(
        profile["group"],
        profile["base_frame"],
        profile["link"],
        tuple(names),
        tuple(start),
        (segment,),
        tuple(tool["position"]),
        pipeline=profile["pipeline"],
    )
