"""Measured hand-eye teaching paths and deterministic sampling, without robot IO."""

import copy
import math

import numpy as np

from .geometry import pose_distance, pose_matrix


def measured_point(state, *, mode, frames):
    backend = "sim" if state.get("backend") == "simulation" else state.get("backend")
    if backend != mode or not state.get("connected") or state.get("errors"):
        raise ValueError("recording requires connected, healthy robot feedback")
    if not 0 <= state.get("feedback_age", math.inf) < 0.2:
        raise ValueError("recording requires fresh measured feedback")
    if state.get("frames") != frames:
        raise ValueError("robot coordinate configuration changed during teaching")
    names, positions = state.get("joint_names"), state.get("positions")
    if (
        not names
        or len(set(names)) != len(names)
        or not positions
        or len(names) != len(positions)
        or not np.isfinite(positions).all()
    ):
        raise ValueError("measured joint identities and positions are required")
    pose_matrix(state["tcp_pose"])
    stamp = state.get("timestamp")
    if type(stamp) not in (int, float) or not math.isfinite(stamp):
        raise ValueError("measured source timestamp required")
    return copy.deepcopy(
        dict(timestamp=stamp, joint_names=names, positions=positions, pose=state["tcp_pose"])
    )


def sample_path(points, count, *, rotation_scale_m=0.1):
    """Uniform SE(3) arc length; select actual measurements, never invented poses.

    Translation and rotation both count: an in-place wrist rotation is informative
    for hand-eye calibration. A radian contributes rotation_scale_m metres.
    Stationary samples contribute no arc length. Duplicate selected poses fail.
    """
    if type(count) is not int or not 2 <= count <= 300:
        raise ValueError("sample count must be between 2 and 300")
    if len(points) < count:
        raise ValueError("record more distinct positions before sampling")
    length = [0.0]
    for before, after in zip(points, points[1:]):
        if before["joint_names"] != after["joint_names"]:
            raise ValueError("joint identity changed during teaching")
        if after["timestamp"] <= before["timestamp"]:
            raise ValueError("teaching source timestamps must increase")
        distance, rotation = pose_distance(before["pose"], after["pose"])
        length.append(length[-1] + math.hypot(distance, rotation_scale_m * rotation))
    if length[-1] <= 1e-6:
        raise ValueError("recorded trajectory has no pose change")
    arc = np.asarray(length)
    indices = []
    for target in np.linspace(0, length[-1], count):
        index = int(np.argmin(np.abs(arc - target)))
        if index in indices:
            raise ValueError("record more positions or reduce the sampling count")
        indices.append(index)
    return select_path(points, indices)


def validate_waypoints(points):
    if not points or len(points) > 300:
        raise ValueError("select between 1 and 300 measured waypoints")
    result = copy.deepcopy(points)
    for i, point in enumerate(result):
        for earlier in result[:i]:
            distance, rotation = pose_distance(earlier["pose"], point["pose"])
            if distance < 0.002 and rotation < 0.01:
                raise ValueError("sampled poses are too similar; extend teaching or reduce count")
        point["id"] = f"point_{i + 1:03d}"
        # Distributed holdout observations are frozen before image acquisition.
        point["split"] = "validation" if (i + 1) % 6 == 0 else "fit"
    return result


def select_path(points, indices):
    """Select existing measurements in their recorded order, without interpolation."""
    if (
        not isinstance(indices, list)
        or not 2 <= len(indices) <= 300
        or any(type(i) is not int or not 0 <= i < len(points) for i in indices)
        or any(a >= b for a, b in zip(indices, indices[1:]))
    ):
        raise ValueError("select 2..300 distinct recorded indices in increasing order")
    selected = [dict(points[i], recorded_index=i) for i in indices]
    for before, after in zip(selected, selected[1:]):
        if (
            before["joint_names"] != after["joint_names"]
            or after["timestamp"] <= before["timestamp"]
        ):
            raise ValueError(
                "selected measurements require consistent joints and increasing timestamps"
            )
    return validate_waypoints(selected)
