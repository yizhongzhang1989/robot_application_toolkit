"""Public MoveIt messages, SI geometry and strict unsupported-field rejection."""

from dataclasses import replace

import pytest

pytest.importorskip("moveit_msgs.msg")

from moveit_msgs.msg import Constraints
from rclpy.serialization import deserialize_message, serialize_message
from robot_application_toolkit.motion_sequence import (
    CartesianSegment,
    CartesianSequence,
    parse_sequence,
)


def sequence(joints=6):
    return CartesianSequence(
        group="manipulator",
        base_frame="robot/base_link",
        link="flange",
        joint_names=tuple(f"joint_{i}" for i in range(joints)),
        start_positions=(0.1,) * joints,
        target_offset=(0.003, -0.004, 0.02),
        segments=(
            CartesianSegment((0.2, 0.03, 0.1), (0.5, -0.5, 0.5, 0.5), 0.3, 0.5, blend_radius=0.001),
            CartesianSegment(
                (0.25, 0.03, 0.1),
                (0.5, -0.5, 0.5, 0.5),
                1.0,
                0.01,
                via=(0.225, 0.03, 0.15),
            ),
        ),
    )


@pytest.mark.parametrize("joints", [4, 6, 7])
def test_standard_serialization_preserves_pose_rates_offset_and_interim(joints):
    original = sequence(joints)
    request = original.message()
    # Exercise the real ROS type support, not a local message substitute.
    wire = deserialize_message(serialize_message(request), type(request))
    recovered = parse_sequence(wire, max_items=100, pipelines=[original.pipeline])
    assert recovered == original
    assert [item.req.planner_id for item in wire.items] == ["LIN", "CIRC"]
    assert wire.items[0].req.start_state.joint_state.name == list(original.joint_names)
    assert not wire.items[1].req.start_state.joint_state.name
    assert wire.items[1].req.path_constraints.name == "interim"
    assert wire.items[1].blend_radius == 0


@pytest.mark.parametrize("value", [0, -0.1, 1.01, float("nan"), float("inf"), True])
@pytest.mark.parametrize("field", ["velocity_scale", "acceleration_scale"])
def test_invalid_scale_never_defaults_to_full_speed(field, value):
    with pytest.raises(ValueError):
        replace(sequence().segments[0], **{field: value})


def test_invalid_geometry_and_terminal_blending_rejected():
    original = sequence()
    for change in (
        dict(position=(float("nan"), 0, 0)),
        dict(orientation=(0, 0, 0, 0.9)),
        dict(via=(0, float("inf"), 1)),
        dict(blend_radius=-1),
        dict(position_tolerance=0),
    ):
        with pytest.raises(ValueError):
            replace(original.segments[0], **change)
    with pytest.raises(ValueError, match="last sequence"):
        replace(original, segments=original.segments[:1])
    with pytest.raises(ValueError, match="unique"):
        replace(original, joint_names=("a", "a"), start_positions=(0, 0))


@pytest.mark.parametrize(
    "mutation",
    [
        lambda m: setattr(m.items[0].req.start_state, "is_diff", True),
        lambda m: setattr(m.items[1].req, "group_name", "another_robot"),
        lambda m: setattr(m.items[1].req, "pipeline_id", "another_pipeline"),
        lambda m: setattr(m.items[1].req, "max_velocity_scaling_factor", 0.0),
        lambda m: setattr(m.items[1].req, "max_acceleration_scaling_factor", float("nan")),
        lambda m: setattr(m.items[1].req, "planner_id", "PTP"),
        lambda m: setattr(m.items[1].req.path_constraints, "name", "center"),
        lambda m: setattr(m.items[0].req.goal_constraints[0], "name", "unhandled_constraint"),
        lambda m: setattr(m.items[0].req, "path_constraints", Constraints(name="extra")),
        lambda m: setattr(m.items[0].req, "max_cartesian_speed", 0.01),
        lambda m: setattr(
            m.items[0].req.goal_constraints[0].position_constraints[0], "weight", 0.0
        ),
        lambda m: setattr(
            m.items[1].req.goal_constraints[0].orientation_constraints[0],
            "absolute_z_axis_tolerance",
            1.0,
        ),
        lambda m: setattr(m.items[1].req.start_state.joint_state, "name", ["unhandled_start"]),
        lambda m: setattr(m.items[0].req, "goal_constraints", []),
    ],
)
def test_driver_subset_rejects_unhandled_moveit_requirements(mutation):
    original = sequence()
    message = original.message()
    mutation(message)
    with pytest.raises(ValueError):
        parse_sequence(message, max_items=100, pipelines=[original.pipeline])


def test_driver_capacity_and_pipeline_are_explicit():
    original = sequence()
    with pytest.raises(ValueError, match="1..1"):
        parse_sequence(original.message(), max_items=1, pipelines=[original.pipeline])
    with pytest.raises(ValueError, match="pipeline"):
        parse_sequence(original.message(), max_items=100, pipelines=["another_pipeline"])
