"""Basic received robot state validation; never motion authorization."""

import math


def validate_state(state: object) -> str | None:
    if not isinstance(state, dict):
        return "state must be an object"
    if type(state.get("connected")) is not bool:
        return "missing/invalid connected"
    if not isinstance(state.get("errors"), list):
        return "missing/invalid errors"
    age = state.get("feedback_age")
    if type(age) not in (int, float) or not math.isfinite(age) or age < 0:
        return "missing/invalid feedback_age"
    names = state.get("joint_names")
    if (
        not isinstance(names, list)
        or not names
        or any(not isinstance(name, str) or not name for name in names)
        or len(set(names)) != len(names)
    ):
        return "missing/invalid joint_names"
    for key in ("positions", "velocities", "efforts"):
        values = state.get(key)
        if (
            not isinstance(values, list)
            or len(values) != len(names)
            or any(type(v) not in (int, float) or not math.isfinite(v) for v in values)
        ):
            return f"missing/invalid {key}"
    return None
