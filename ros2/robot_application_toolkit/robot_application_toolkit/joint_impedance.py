"""Joint impedance in SI units, independent of a robot protocol or ROS process.

Adapters own gravity, torque encoding, feedback freshness, and mode transitions.
Updating this profile never performs I/O or changes a motion reference.
"""

import math
from dataclasses import dataclass

import numpy as np


def vector(value, count, label):
    result = np.asarray(value, dtype=float)
    if result.shape != (count,) or not np.isfinite(result).all():
        raise ValueError(f"{label} requires {count} finite values")
    return result


@dataclass(frozen=True)
class Gains:
    stiffness: tuple
    damping: tuple
    revision: int = 0


class JointImpedance:
    """Atomic gains and a position/velocity/feedforward torque law."""

    def __init__(self, names, stiffness, damping, *, stiffness_max, damping_max):
        self.names = tuple(names)
        if (
            not self.names
            or len(set(self.names)) != len(self.names)
            or not all(isinstance(name, str) and name for name in self.names)
        ):
            raise ValueError("Unique ordered joint names required")
        self.maximum = dict(stiffness=stiffness_max, damping=damping_max)
        if not all(math.isfinite(v) and v > 0 for v in self.maximum.values()):
            raise ValueError("Finite positive gain bounds required")
        self.gains = Gains(self._gain(stiffness, "stiffness"), self._gain(damping, "damping"))
        self.applied_revision = None

    def _gain(self, values, field):
        values = vector(values, len(self.names), field)
        if np.any(values <= 0) or np.any(values > self.maximum[field]):
            raise ValueError(f"{field} must be positive and at most {self.maximum[field]}")
        return tuple(float(value) for value in values)

    def parameter_schema(self):
        return {
            "impedance." + field: dict(
                value=list(getattr(self.gains, field)),
                minimum=0.0,
                maximum=self.maximum[field],
                minimum_exclusive=True,
                unit="Nm/rad" if field == "stiffness" else "Nm/(rad/s)",
            )
            for field in ("stiffness", "damping")
        }

    def configure(self, changes):
        values = dict(stiffness=self.gains.stiffness, damping=self.gains.damping)
        for name, value in changes.items():
            if name not in ("impedance.stiffness", "impedance.damping"):
                raise ValueError("Unsupported impedance parameter: " + name)
            field = name.split(".", 1)[1]
            values[field] = self._gain(value, field)
        if any(values[field] != getattr(self.gains, field) for field in values):
            self.gains = Gains(**values, revision=self.gains.revision + 1)

    def torque(self, position, velocity, target, *, target_velocity=None, feedforward=None):
        count = len(self.names)
        q = vector(position, count, "position")
        dq = vector(velocity, count, "velocity")
        desired = vector(target, count, "target")
        desired_velocity = vector(
            [0.0] * count if target_velocity is None else target_velocity, count, "target velocity"
        )
        effort = vector([0.0] * count if feedforward is None else feedforward, count, "feedforward")
        gains = self.gains
        result = np.asarray(gains.stiffness) * (desired - q)
        result += np.asarray(gains.damping) * (desired_velocity - dq) + effort
        if not np.isfinite(result).all():
            raise ValueError("Impedance torque overflow")
        return result, gains.revision

    def applied(self, revision):
        # Call only after the hardware output cycle accepted this exact revision.
        if type(revision) is not int or not 0 <= revision <= self.gains.revision:
            raise ValueError("Unknown impedance revision")
        self.applied_revision = revision

    def state(self):
        return dict(
            stiffness=list(self.gains.stiffness),
            damping=list(self.gains.damping),
            revision=self.gains.revision,
            applied_revision=self.applied_revision,
            implementation="host_joint_impedance",
            parameters=self.parameter_schema(),
        )
