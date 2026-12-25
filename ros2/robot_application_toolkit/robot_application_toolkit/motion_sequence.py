"""Typed Cartesian sequences using the public MoveIt/Pilz ROS message contract.

No robot SDK, model, ROS node, or command is created on import. Driver-side
consumers must reject requests they cannot honor; a parser is not admission.
"""

import math
from dataclasses import dataclass


def _numbers(values, size, label):
    values = tuple(values)
    if len(values) != size or any(
        type(v) not in (int, float) or not math.isfinite(v) for v in values
    ):
        raise ValueError(f"{label} requires {size} finite numbers")
    return tuple(float(v) for v in values)


def _positive(value, label, maximum=math.inf):
    if type(value) not in (int, float) or not math.isfinite(value) or not 0 < value <= maximum:
        raise ValueError(f"{label} must be positive and at most {maximum}")
    return float(value)


def _name(value, label):
    if (
        not isinstance(value, str)
        or not value
        or value.strip() != value
        or any(c.isspace() or ord(c) < 32 for c in value)
    ):
        raise ValueError(f"Invalid {label}")
    return value


@dataclass(frozen=True)
class CartesianSegment:
    """A constrained point on a link, in the specified base frame (SI/xyzw)."""

    position: tuple
    orientation: tuple
    velocity_scale: float
    acceleration_scale: float
    via: tuple | None = None
    blend_radius: float = 0.0
    position_tolerance: float = 1e-6
    orientation_tolerance: float = 1e-6

    def __post_init__(self):
        object.__setattr__(self, "position", _numbers(self.position, 3, "position"))
        quaternion = _numbers(self.orientation, 4, "orientation")
        if not math.isclose(sum(v * v for v in quaternion), 1.0, abs_tol=1e-8):
            raise ValueError("Orientation must be a normalized xyzw quaternion")
        object.__setattr__(self, "orientation", quaternion)
        for key in ("velocity_scale", "acceleration_scale"):
            # MoveIt substitutes 1.0 for invalid/zero factors. Never do that
            # implicitly when consuming a reviewed verification request.
            object.__setattr__(self, key, _positive(getattr(self, key), key, 1.0))
        for key in ("position_tolerance", "orientation_tolerance"):
            object.__setattr__(self, key, _positive(getattr(self, key), key))
        if self.via is not None:
            object.__setattr__(self, "via", _numbers(self.via, 3, "circular interim point"))
        if (
            type(self.blend_radius) not in (int, float)
            or not math.isfinite(self.blend_radius)
            or self.blend_radius < 0
        ):
            raise ValueError("Blend radius must be finite and nonnegative")
        object.__setattr__(self, "blend_radius", float(self.blend_radius))


@dataclass(frozen=True)
class CartesianSequence:
    group: str
    base_frame: str
    link: str
    joint_names: tuple
    start_positions: tuple
    segments: tuple
    target_offset: tuple = (0.0, 0.0, 0.0)
    pipeline: str = "pilz_industrial_motion_planner"
    planning_time: float = 10.0

    def __post_init__(self):
        for key in ("group", "base_frame", "link", "pipeline"):
            _name(getattr(self, key), key)
        names = tuple(self.joint_names)
        if not names or len(set(names)) != len(names):
            raise ValueError("Joint names must be nonempty and unique")
        for name in names:
            _name(name, "joint name")
        object.__setattr__(self, "joint_names", names)
        object.__setattr__(
            self, "start_positions", _numbers(self.start_positions, len(names), "start positions")
        )
        object.__setattr__(self, "target_offset", _numbers(self.target_offset, 3, "target offset"))
        segments = tuple(self.segments)
        if not segments or any(not isinstance(s, CartesianSegment) for s in segments):
            raise ValueError("Expected nonempty Cartesian segments")
        if segments[-1].blend_radius:
            raise ValueError("The last sequence item must have zero blend radius")
        object.__setattr__(self, "segments", segments)
        object.__setattr__(self, "planning_time", _positive(self.planning_time, "planning time"))

    def message(self):
        """Build an ordinary MotionSequenceRequest, usable by a MoveIt server."""
        from geometry_msgs.msg import Point, Pose, Quaternion, Vector3
        from moveit_msgs.msg import (
            Constraints,
            MotionSequenceItem,
            MotionSequenceRequest,
            OrientationConstraint,
            PositionConstraint,
        )
        from shape_msgs.msg import SolidPrimitive

        def position_constraint(xyz, tolerance):
            constraint = PositionConstraint(link_name=self.link, weight=1.0)
            constraint.header.frame_id = self.base_frame
            constraint.target_point_offset = Vector3(**dict(zip("xyz", self.target_offset)))
            constraint.constraint_region.primitives = [
                SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[tolerance])
            ]
            constraint.constraint_region.primitive_poses = [
                Pose(position=Point(**dict(zip("xyz", xyz))), orientation=Quaternion(w=1.0))
            ]
            return constraint

        result = MotionSequenceRequest()
        for index, segment in enumerate(self.segments):
            item = MotionSequenceItem(blend_radius=segment.blend_radius)
            request = item.req
            request.group_name = self.group
            request.pipeline_id = self.pipeline
            request.planner_id = "CIRC" if segment.via is not None else "LIN"
            request.num_planning_attempts = 1
            request.allowed_planning_time = self.planning_time
            request.max_velocity_scaling_factor = segment.velocity_scale
            request.max_acceleration_scaling_factor = segment.acceleration_scale
            # Pilz requires an explicit start state only for the first item.
            if index == 0:
                request.start_state.joint_state.name = list(self.joint_names)
                request.start_state.joint_state.position = list(self.start_positions)
            orientation = OrientationConstraint(link_name=self.link, weight=1.0)
            orientation.header.frame_id = self.base_frame
            orientation.orientation = Quaternion(**dict(zip("xyzw", segment.orientation)))
            orientation.absolute_x_axis_tolerance = segment.orientation_tolerance
            orientation.absolute_y_axis_tolerance = segment.orientation_tolerance
            orientation.absolute_z_axis_tolerance = segment.orientation_tolerance
            goal = Constraints()
            goal.position_constraints = [
                position_constraint(segment.position, segment.position_tolerance)
            ]
            goal.orientation_constraints = [orientation]
            request.goal_constraints = [goal]
            if segment.via is not None:
                request.path_constraints.name = "interim"
                request.path_constraints.position_constraints = [
                    position_constraint(segment.via, segment.position_tolerance)
                ]
            result.items.append(item)
        return result


def parse_sequence(message, *, max_items, pipelines):
    """Strict driver-side subset: fixed link/frame, LIN/CIRC and explicit scales.

    Re-encoding detects unsupported fields rather than silently discarding scene,
    workspace, trajectory, tolerance, reference, or start-state requirements.
    Each driver additionally validates geometry, rates, state and control rights.
    """
    if type(max_items) is not int or max_items < 1:
        raise ValueError("Expected a positive sequence capacity")
    if not message.items or len(message.items) > max_items:
        raise ValueError(f"Expected 1..{max_items} sequence items")
    first = message.items[0].req
    if first.pipeline_id not in pipelines:
        raise ValueError("Unsupported planning pipeline")
    segments = []
    try:
        first_position = first.goal_constraints[0].position_constraints[0]
        for item in message.items:
            request = item.req
            if request.planner_id not in ("LIN", "CIRC"):
                raise ValueError("Only LIN and CIRC planners are supported")
            position = request.goal_constraints[0].position_constraints[0]
            orientation = request.goal_constraints[0].orientation_constraints[0]
            point = position.constraint_region.primitive_poses[0].position
            quaternion = orientation.orientation
            via = None
            if request.planner_id == "CIRC":
                interim = request.path_constraints.position_constraints[0]
                p = interim.constraint_region.primitive_poses[0].position
                via = (p.x, p.y, p.z)
            segments.append(
                CartesianSegment(
                    (point.x, point.y, point.z),
                    (quaternion.x, quaternion.y, quaternion.z, quaternion.w),
                    request.max_velocity_scaling_factor,
                    request.max_acceleration_scaling_factor,
                    via=via,
                    blend_radius=item.blend_radius,
                    position_tolerance=position.constraint_region.primitives[0].dimensions[0],
                    orientation_tolerance=orientation.absolute_x_axis_tolerance,
                )
            )
        offset = first_position.target_point_offset
        sequence = CartesianSequence(
            first.group_name,
            first_position.header.frame_id,
            first_position.link_name,
            tuple(first.start_state.joint_state.name),
            tuple(first.start_state.joint_state.position),
            tuple(segments),
            target_offset=(offset.x, offset.y, offset.z),
            pipeline=first.pipeline_id,
            planning_time=first.allowed_planning_time,
        )
    except (IndexError, AttributeError) as exc:
        raise ValueError("Incomplete Cartesian sequence constraints") from exc
    if sequence.message() != message:
        raise ValueError("Unsupported or inconsistent Cartesian sequence fields")
    return sequence
