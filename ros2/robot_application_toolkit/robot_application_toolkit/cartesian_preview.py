"""Read-only bounded Cartesian reachability preview using the controller's own planner."""

import copy
import math

import numpy as np

from .tcp_configuration import model_binding, require_stationary


def preview(controller, poses, *, speed=0.005, angular_speed=0.05):
    if not isinstance(poses, list) or not 1 <= len(poses) <= 74:
        raise ValueError("Preview requires 1..74 Cartesian poses")
    if any(
        type(x) not in (int, float) or not math.isfinite(x) or not 0 < x <= limit
        for x, limit in ((speed, 0.01), (angular_speed, 0.08))
    ):
        raise ValueError("Preview speed exceeds validation limits")
    with controller._lock:
        state = controller.state()
        require_stationary(state)
        if state["mode"] not in {"idle", "disabled"}:
            raise RuntimeError("Stop before previewing a Cartesian path")
        frames = copy.deepcopy(state["frames"])
        identity = model_binding(controller.info())
        planner = copy.copy(controller.planner)
        planner.model = copy.copy(controller.model)
        start = np.asarray(state["positions"], dtype=float)
    q, segments = start.copy(), []
    for pose in poses:
        plan = planner.cartesian(q, pose, speed=speed, angular_speed=angular_speed)
        if plan.duration < 1.0:
            plan = planner.cartesian(
                q, pose, duration=1.0, speed=speed, angular_speed=angular_speed
            )
        end = plan.sample(plan.duration)[0]
        if np.max(np.abs(plan.positions - q)) > 0.25:
            raise ValueError(
                "Preview requires excessive joint travel; reduce tilt or change start pose"
            )
        segments.append(dict(duration=float(plan.duration), end_positions=end.tolist()))
        q = end
    with controller._lock:
        if controller.frames() != frames or model_binding(controller.info()) != identity:
            raise RuntimeError("Coordinate/model configuration changed during preview")
    return dict(
        start_positions=start.tolist(),
        frames=frames,
        model_binding=identity,
        segments=segments,
        duration=sum(s["duration"] for s in segments),
        collision_checked=False,
        physical_accuracy_verified=False,
    )
