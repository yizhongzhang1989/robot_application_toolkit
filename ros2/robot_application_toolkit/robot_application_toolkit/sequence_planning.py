"""Model-injected, timed LIN/CIRC planning for standard trajectory controllers.

This is a driver-side planner, not a task-side IK implementation. It supports
exact stops and already tangent joins. It does not invent corner fillets or
claim collision checking. All rate bases are explicit planning configuration.
"""

import math
from dataclasses import dataclass

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.spatial.transform import Rotation, Slerp

from .motion_planning import Plan, Planner, vector


@dataclass(frozen=True)
class SequenceLimits:
    velocity: tuple
    acceleration: tuple
    linear_velocity: float
    angular_velocity: float

    def __post_init__(self):
        for key in ("velocity", "acceleration"):
            values = tuple(getattr(self, key))
            if not values or any(
                type(v) not in (int, float) or not math.isfinite(v) or v <= 0 for v in values
            ):
                raise ValueError(f"Sequence {key} requires explicit positive finite joint limits")
            object.__setattr__(self, key, values)
        if len(self.velocity) != len(self.acceleration):
            raise ValueError("Sequence velocity and acceleration counts differ")
        for key in ("linear_velocity", "angular_velocity"):
            v = getattr(self, key)
            if type(v) not in (int, float) or not math.isfinite(v) or v <= 0:
                raise ValueError(f"Sequence {key} must be positive and finite")


class Curve:
    def __init__(self, begin, segment):
        self.begin = np.asarray(begin[:3, 3])
        self.end = np.asarray(segment.position)
        self.delta = self.end - self.begin
        self.rotations = Rotation.from_matrix(
            [begin[:3, :3], Rotation.from_quat(segment.orientation).as_matrix()]
        )
        self.rotation = Slerp([0, 1], self.rotations)
        self.angle = (self.rotations[0].inv() * self.rotations[1]).magnitude()
        self.arc = segment.via is not None
        if not self.arc:
            self.length = np.linalg.norm(self.delta)
            if self.length < 1e-10 and self.angle < 1e-10:
                raise ValueError("Sequence contains a zero-length item")
            return
        a, b = np.asarray(segment.via) - self.begin, self.delta
        normal = np.cross(a, b)
        n2 = np.dot(normal, normal)
        if n2 < 1e-20:
            raise ValueError("CIRC requires three distinct non-collinear points")
        self.center = self.begin + (
            np.dot(a, a) * np.cross(b, normal) + np.dot(b, b) * np.cross(normal, a)
        ) / (2 * n2)
        self.radius = np.linalg.norm(self.begin - self.center)
        self.e1 = (self.begin - self.center) / self.radius
        self.e2 = np.cross(normal / np.sqrt(n2), self.e1)
        av, ae = self._angle(np.asarray(segment.via)), self._angle(self.end)
        if av > ae:
            av -= 2 * math.pi
            ae -= 2 * math.pi
        self.sweep = ae
        self.length = abs(ae) * self.radius

    def _angle(self, position):
        p = position - self.center
        return math.atan2(np.dot(p, self.e2), np.dot(p, self.e1)) % (2 * math.pi)

    def matrix(self, u):
        t = np.eye(4)
        t[:3, :3] = self.rotation(float(u)).as_matrix()
        t[:3, 3] = (
            self.center
            + self.radius
            * (math.cos(self.sweep * u) * self.e1 + math.sin(self.sweep * u) * self.e2)
            if self.arc
            else self.begin + self.delta * u
        )
        return t

    def tangent(self, u):
        if self.arc:
            return np.sign(self.sweep) * (
                -math.sin(self.sweep * u) * self.e1 + math.cos(self.sweep * u) * self.e2
            )
        return self.delta / self.length if self.length else np.zeros(3)

    def error(self, transform, lo, hi):
        """Distance to the intended portion, allowing nonuniform progress."""
        xyz = transform[:3, 3]
        if self.arc:
            angle = self._angle(xyz)
            if self.sweep < 0:
                angle -= 2 * math.pi
            # Resolve the branch at the start in either rotation direction.
            candidates = [angle / self.sweep + k * 2 * math.pi / self.sweep for k in (-1, 0, 1)]
            u = min(candidates, key=lambda v: abs(v - np.clip(v, lo, hi)))
        elif self.length > 1e-10:
            u = np.dot(xyz - self.begin, self.delta) / self.length**2
        else:
            u = (
                self.rotations[0].inv() * Rotation.from_matrix(transform[:3, :3])
            ).magnitude() / self.angle
        wanted = self.matrix(np.clip(u, lo, hi))
        return (
            np.linalg.norm(xyz - wanted[:3, 3]),
            (
                Rotation.from_matrix(wanted[:3, :3]).inv() * Rotation.from_matrix(transform[:3, :3])
            ).magnitude(),
        )


@dataclass
class SequencePlan:
    plan: Plan
    segment_end_times: list
    reference_rates: list


def _peaks(plan):
    """Exact per-interval joint velocity and acceleration extrema of a cubic."""
    a, b, c, _ = plan._spline.c
    dt = np.diff(plan.times)[:, None]
    end_v = 3 * a * dt**2 + 2 * b * dt + c
    roots = np.divide(-b, 3 * a, out=np.zeros_like(a), where=abs(a) > 1e-20)
    roots = np.clip(roots, 0, dt)
    middle_v = 3 * a * roots**2 + 2 * b * roots + c
    velocity = np.maximum(np.maximum(abs(c), abs(end_v)), abs(middle_v))
    acceleration = np.maximum(abs(2 * b), abs(6 * a * dt + 2 * b))
    return velocity, acceleration


def _retime_path(parameters, positions, owners, sequence, limits):
    """Forward/backward path speed propagation, with a curvature budget.

    The parameter is nominal Cartesian travel time independent of sampling
    density. Half each joint's acceleration budget covers curvature and half
    covers speeding up/slowing down. Delivered Hermite extrema are checked again
    below. These are reference bounds, not claims about actuator response.
    """
    geometry = CubicSpline(parameters, positions)
    geometric_plan = Plan(np.asarray(parameters), np.asarray(positions), geometry(parameters, 1))
    tangent, curvature = _peaks(geometric_plan)
    velocity_scales = np.asarray([sequence.segments[i].velocity_scale for i in owners])
    acceleration_scales = np.asarray([sequence.segments[i].acceleration_scale for i in owners])
    joint_v = np.asarray(limits.velocity)[None, :] * velocity_scales[:, None]
    joint_a = np.asarray(limits.acceleration)[None, :] * acceleration_scales[:, None]
    interval_v = np.minimum(
        velocity_scales,
        np.minimum(
            np.min(joint_v / np.maximum(tangent, 1e-12), axis=1),
            np.sqrt(np.min(joint_a / 2 / np.maximum(curvature, 1e-12), axis=1)),
        ),
    )
    interval_a = np.min(joint_a / 2 / np.maximum(tangent, 1e-12), axis=1)
    speed = np.r_[0.0, np.minimum(interval_v[:-1], interval_v[1:]), 0.0]
    distances = np.diff(parameters)
    for i, distance in enumerate(distances):
        speed[i + 1] = min(speed[i + 1], math.sqrt(speed[i] ** 2 + 2 * interval_a[i] * distance))
    for i in range(len(distances) - 1, -1, -1):
        speed[i] = min(speed[i], math.sqrt(speed[i + 1] ** 2 + 2 * interval_a[i] * distances[i]))
    times = np.r_[0.0, np.cumsum(2 * distances / (speed[:-1] + speed[1:]))]
    return Plan(times, np.asarray(positions), geometry(parameters, 1) * speed[:, None])


def plan_sequence(model, sequence, limits, *, check=lambda: None, max_points=20000):
    """Plan with full model FK/IK, phase limits and continuous tangent joins.

    Each exact-stop block gets one geometric joint spline. Forward/backward
    propagation slows ahead of phase boundaries; a final common stretch enforces
    the delivered Hermite reference's exact joint velocity/acceleration extrema.
    This is bounded retiming, not time optimality or a jerk guarantee.
    Cartesian interpolation is checked at quarter intervals and refined on
    failure. The returned evidence describes reference values, not measurements.
    """
    if set(sequence.joint_names) != set(model.names):
        raise ValueError("Sequence joint names differ from the loaded model")
    if len(limits.velocity) != len(model.names):
        raise ValueError("Sequence limits differ from the loaded joint count")
    start = vector(
        [sequence.start_positions[sequence.joint_names.index(n)] for n in model.names],
        len(model.names),
        "sequence start",
    )
    validator = Planner(model)
    validator.joints(start)
    begin = model.forward(start)
    curves = []
    for i, item in enumerate(sequence.segments):
        curve = Curve(begin, item)
        previous_radius = sequence.segments[i - 1].blend_radius if i else 0
        if previous_radius + item.blend_radius >= np.linalg.norm(curve.delta) and (
            previous_radius or item.blend_radius
        ):
            raise ValueError("Sequence blend regions overlap")
        if previous_radius and (
            curves[-1].angle > 1e-9
            or curve.angle > 1e-9
            or np.linalg.norm(curves[-1].tangent(1) - curve.tangent(0)) > 1e-5
        ):
            raise ValueError("This pipeline blends only tangent paths with constant orientation")
        curves.append(curve)
        begin = curve.matrix(1)

    combined_t, combined_q, combined_v, ends, rates = [0.0], [start], [np.zeros(len(start))], [], []
    first = 0
    for last, item in enumerate(sequence.segments):
        if item.blend_radius:
            continue
        group = range(first, last + 1)
        for refinement in range(6):
            times, positions, owners, fractions = [0.0], [combined_q[-1]], [], []
            boundaries = []
            for index in group:
                check()
                curve = curves[index]
                steps = (
                    max(8, math.ceil(curve.length / 0.002), math.ceil(curve.angle / 0.02))
                    * 2**refinement
                )
                if len(combined_q) + len(positions) + steps > max_points:
                    raise ValueError("Sequence exceeds the trajectory point budget")
                duration = max(
                    curve.length / limits.linear_velocity,
                    curve.angle / limits.angular_velocity,
                )
                initial_t = times[-1]
                for j in range(1, steps + 1):
                    if j % 16 == 0:
                        check()
                    goal = model.inverse(curve.matrix(j / steps), positions[-1])
                    goal = validator.joints(goal)
                    if np.max(abs(goal - positions[-1])) > 0.3:
                        raise ValueError("Cartesian sequence crosses an IK branch discontinuity")
                    times.append(initial_t + duration * j / steps)
                    positions.append(goal)
                    owners.append(index)
                    fractions.append(((j - 1) / steps, j / steps))
                boundaries.append(len(times) - 1)
            candidate = _retime_path(times, positions, owners, sequence, limits)
            times = candidate.times.tolist()
            valid = True
            cartesian_ratio = 1.0
            for k, (index, (lo, hi)) in enumerate(zip(owners, fractions)):
                if k % 64 == 0:
                    check()
                phase = sequence.segments[index]
                previous_pose = None
                sample_dt = (times[k + 1] - times[k]) / 4
                for t in np.linspace(times[k], times[k + 1], 5):
                    q, _ = candidate.sample(t)
                    actual_pose = model.forward(q)
                    pe, re = curves[index].error(actual_pose, lo, hi)
                    if previous_pose is not None:
                        dp = np.linalg.norm(actual_pose[:3, 3] - previous_pose[:3, 3])
                        dr = Rotation.from_matrix(
                            previous_pose[:3, :3].T @ actual_pose[:3, :3]
                        ).magnitude()
                        cartesian_ratio = max(
                            cartesian_ratio,
                            dp / sample_dt / limits.linear_velocity / phase.velocity_scale,
                            dr / sample_dt / limits.angular_velocity / phase.velocity_scale,
                        )
                    previous_pose = actual_pose
                    if pe > phase.position_tolerance or re > phase.orientation_tolerance:
                        valid = False
                        break
                if not valid:
                    break
            if valid:
                break
        else:
            raise ValueError("Joint interpolation cannot meet the Cartesian path tolerances")
        # Exact joint extrema, including both sides of every acceleration knot.
        validator.validate(candidate)
        vp, ap = _peaks(candidate)
        vl = (
            np.asarray([limits.velocity for _ in owners])
            * np.asarray([sequence.segments[i].velocity_scale for i in owners])[:, None]
        )
        al = (
            np.asarray([limits.acceleration for _ in owners])
            * np.asarray([sequence.segments[i].acceleration_scale for i in owners])[:, None]
        )
        stretch = (
            max(cartesian_ratio * 1.01, float(np.max(vp / vl)), math.sqrt(float(np.max(ap / al))))
            * 1.001
        )
        candidate = candidate.scale_time(stretch)
        offset = combined_t[-1]
        for index, boundary in zip(group, boundaries):
            selected = np.asarray(owners) == index
            ends.append(offset + candidate.times[boundary])
            rates.append(
                dict(
                    velocity_scale=sequence.segments[index].velocity_scale,
                    acceleration_scale=sequence.segments[index].acceleration_scale,
                    reference_joint_velocity_peak=(vp[selected].max(axis=0) / stretch).tolist(),
                    reference_joint_acceleration_peak=(
                        ap[selected].max(axis=0) / stretch**2
                    ).tolist(),
                    block_time_stretch=stretch,
                )
            )
        combined_t.extend(offset + candidate.times[1:])
        combined_q.extend(candidate.positions[1:])
        combined_v.extend(candidate.velocities[1:])
        first = last + 1
    check()
    return SequencePlan(
        Plan(np.asarray(combined_t), np.asarray(combined_q), np.asarray(combined_v)), ends, rates
    )
