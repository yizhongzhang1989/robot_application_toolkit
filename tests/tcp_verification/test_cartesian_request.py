"""Rigid target conversion independent of robot IK and number of joints."""

import numpy as np
import pytest
from robot_application_toolkit.cartesian_request import single_tcp_request
from robot_application_toolkit.motion_planning import matrix_pose, pose_matrix
from scipy.spatial.transform import Rotation
from test_ros_sequence import scene


@pytest.mark.parametrize("count", [4, 6, 7])
def test_named_tool_and_rotated_reference_constrain_the_selected_tcp(count):
    mount, tool, tcp, _, profile = scene()
    reference = dict(
        position=[0.13, -0.25, 0.02],
        orientation=Rotation.from_euler("zyx", [0.5, 0.2, -0.1]).as_quat().tolist(),
    )
    target = matrix_pose(np.linalg.inv(pose_matrix(reference)) @ pose_matrix(tcp))
    profile.update(min_items=1, start_tolerances=[0.001] * count)
    request = single_tcp_request(
        profile,
        [f"joint{i}" for i in range(count)],
        [0.0] * count,
        target,
        tool,
        reference=reference,
        velocity=0.6,
        acceleration=0.35,
    )
    goal = request.segments[0]
    assert goal.position == pytest.approx(tcp["position"])
    assert (
        Rotation.from_quat(goal.orientation).inv() * Rotation.from_quat(mount["orientation"])
    ).magnitude() < 1e-10
    assert request.target_offset == tuple(tool["position"])
    assert goal.velocity_scale == 0.6 and goal.acceleration_scale == 0.35


@pytest.mark.parametrize("rate", range(1, 101))
def test_every_integer_percentage_is_preserved(rate):
    _, tool, target, _, profile = scene()
    profile.update(min_items=1, scale_resolution=0.01)
    request = single_tcp_request(
        profile,
        [f"j{i}" for i in range(7)],
        [0.0] * 7,
        target,
        tool,
        velocity=rate / 100,
        acceleration=rate / 100,
    )
    assert request.segments[0].velocity_scale == rate / 100
    assert request.segments[0].acceleration_scale == rate / 100


@pytest.mark.parametrize("rate", [0, -0.1, 1.01, float("nan"), True, 0.125])
def test_invalid_or_unrepresentable_rates_are_rejected_not_defaulted(rate):
    _, tool, target, _, profile = scene()
    profile.update(min_items=1, scale_resolution=0.01)
    with pytest.raises(ValueError, match="倍率|velocity_scale"):
        single_tcp_request(
            profile,
            [f"j{i}" for i in range(7)],
            [0.0] * 7,
            target,
            tool,
            velocity=rate,
            acceleration=0.3,
        )


def test_unsupported_single_arc_is_rejected_without_duplicate_items():
    _, tool, target, _, profile = scene()
    profile.update(min_items=1, single_item_planners=["LIN"])
    with pytest.raises(ValueError, match="单段 CIRC"):
        single_tcp_request(
            profile,
            [f"j{i}" for i in range(7)],
            [0.0] * 7,
            target,
            tool,
            via=target,
            velocity=0.5,
            acceleration=0.3,
        )
