"""A single task request for different joint counts and calibrated full tool poses."""

from copy import deepcopy

import numpy as np
import pytest
from robot_application_toolkit.motion_planning import matrix_pose, pose_matrix
from robot_calibration_ros.tcp_verification.geometry import cartesian_route
from robot_calibration_ros.tcp_verification.ros_sequence import compile_sequence, mounting_pose
from scipy.spatial.transform import Rotation


def scene():
    mount = dict(
        position=[0.2, 0.1, 0.2],
        orientation=Rotation.from_euler("xyz", [0.1, 0.2, 0.3]).as_quat().tolist(),
    )
    tool = dict(
        position=[0.01, 0.02, -0.04],
        orientation=Rotation.from_euler("xyz", [-0.2, 0.1, 0.5]).as_quat().tolist(),
    )
    tcp = matrix_pose(pose_matrix(mount) @ pose_matrix(tool))
    p = np.asarray(tcp["position"]) - [0, 0, 0.02]
    board = dict(
        reference=dict(xyz=[p.tolist()]),
        targets=[dict(index=42, point_m=p.tolist())],
        visit_speeds=dict(traverse=50, approach=60, lift=100, **{"return": 100}),
        visit_accelerations=dict(traverse=30, approach=35, lift=100, **{"return": 100}),
        point_distance_mm=-1.0,
    )
    steps = cartesian_route(board, tcp["position"], tcp["orientation"])
    profile = dict(
        evidence_schema=1,
        planning_service="plan_sequence_path",
        sequence_action="sequence_move_group",
        start_tolerances=[1e-4] * 7,
        rate_basis=dict(source="synthetic test configuration", units="test ratio"),
        planned_trajectory_timing="timed_joint_trajectory",
        collision_checked=True,
        producer_heartbeat=True,
        producer_heartbeat_timeout_s=1.0,
        execution=dict(
            planner="moveit2_pilz",
            controller="follow_joint_trajectory",
            cancel="goal_uuid",
            completion="hold_and_release",
            producer_loss="hold_and_release",
        ),
        observation=dict(source="test_actual_feedback", position="measured_joints_fk", rates=[]),
        group="arm",
        base_frame="base_link",
        link="mount",
        pipeline="driver_pipeline",
        min_items=2,
        max_items=1024,
        velocity_scale=[0.01, 1.0],
        acceleration_scale=[0.01, 1.0],
        planners=["LIN", "CIRC"],
        blending="tangent_only",
    )
    return mount, tool, tcp, steps, profile


@pytest.mark.parametrize("count", [4, 6, 7])
def test_no_model_specific_joint_count_and_no_duplicate_return_command(count):
    mount, tool, tcp, steps, profile = scene()
    compiled = compile_sequence(
        profile, [f"joint{i}" for i in range(count)], [0.0] * count, mount, tool, steps
    )
    assert len(compiled.request.segments) == 2  # down, up; up already reaches home
    assert compiled.step_groups == ((0,), (1, 2))
    assert compiled.request.target_offset == tuple(tool["position"])
    for row in compiled.request.segments:
        assert (
            Rotation.from_quat(row.orientation).inv() * Rotation.from_quat(mount["orientation"])
        ).magnitude() < 1e-10
    assert compiled.request.segments[0].velocity_scale == 0.6
    assert compiled.request.segments[0].acceleration_scale == 0.35
    assert np.allclose(pose_matrix(mounting_pose(tcp, tool)), pose_matrix(mount))
    assert steps[-1]["phase"] == "return"  # The frozen evidence remains unchanged.


def test_capacity_and_rate_rejections_are_explicit():
    mount, tool, _, steps, profile = scene()
    with pytest.raises(ValueError, match="capacity"):
        compile_sequence(dict(profile, max_items=1), ["j"], [0.0], mount, tool, steps)
    with pytest.raises(ValueError, match="rate"):
        compile_sequence(
            dict(profile, velocity_scale=[0.01, 0.5]), ["j"], [0.0], mount, tool, steps
        )


def test_declared_resolution_and_path_type_reject_without_rounding():
    mount, tool, _, steps, profile = scene()
    with pytest.raises(ValueError, match="步长 10%"):
        compile_sequence(dict(profile, scale_resolution=0.1), ["j"], [0.0], mount, tool, steps)
    with pytest.raises(ValueError, match="请求 LIN.*CIRC"):
        compile_sequence(dict(profile, planners=["CIRC"]), ["j"], [0.0], mount, tool, steps)


def test_declared_start_pose_uses_joint_fk_and_preserves_native_observation():
    from robot_calibration_ros.tcp_verification.sequence_state import tool_pose

    mount, tool, tcp, _, profile = scene()
    raw = deepcopy(tcp)
    raw["position"][0] += 1e-6
    state = dict(
        tcp_pose=raw,
        kinematic_tcp_pose=tcp,
        frames=dict(tcp=dict(mount_frame="mount"), tool=tool),
    )
    profile["start_pose_field"] = "kinematic_tcp_pose"
    observed_mount, observed_tcp = tool_pose(state, tool, profile)
    assert np.allclose(pose_matrix(observed_mount), pose_matrix(mount), atol=1e-12)
    assert np.allclose(pose_matrix(observed_tcp), pose_matrix(tcp), atol=1e-12)
    assert state["tcp_pose"] == raw
    del state["kinematic_tcp_pose"]
    with pytest.raises(ValueError, match="TCP"):
        tool_pose(state, tool, profile)  # Never fall back to the other observation.


def test_invalid_arc_cannot_silently_become_a_stationary_return():
    mount, tool, _, steps, profile = scene()
    steps = deepcopy(steps)
    steps[-1].update(interpolation="Arc", via_m=[0.2, 0.2, 0.2])
    with pytest.raises(ValueError, match="circular"):
        compile_sequence(profile, ["j"], [0.0], mount, tool, steps)


@pytest.mark.parametrize("where", ["tool", "mount", "step"])
def test_nonunit_quaternion_is_not_silently_normalized(where):
    mount, tool, _, steps, profile = scene()
    subject = {"tool": tool, "mount": mount, "step": steps[0]}[where]
    subject["orientation"] = [0.0, 0.0, 0.0, 2.0]
    with pytest.raises(ValueError, match="normalized"):
        compile_sequence(profile, ["j"], [0.0], mount, tool, steps)
