"""Bounded observation targets derived from measured teaching, without robot IO."""

import copy
import math


def observation_targets(points, info, *, margin_rad=0.1, tolerance_rad=0.08):
    """Preserve taught joints; inset commands from limits for stationary acquisition.

    Tolerance affects this motion's arrival criterion only. Actual measured joints
    and independent stationarity checks must determine the acquired camera pose.
    Large corrections are rejected rather than inventing a different trajectory.
    """
    if "per_motion_joint_tolerance" not in info.get("capabilities", []):
        raise ValueError(
            "controller requires per-motion joint tolerance support for observation sampling"
        )
    if (
        any(
            type(v) not in (int, float) or not math.isfinite(v) for v in (margin_rad, tolerance_rad)
        )
        or not 0 < margin_rad <= 0.1
        or not 0 < tolerance_rad < margin_rad
    ):
        raise ValueError("observation margin and tolerance must be in (0, 0.1] rad")
    names, limits = info["joint_names"], info["joint_limits"]
    if not names or len(names) != len(limits):
        raise ValueError("controller joint identity and limits required")
    bounds = []
    for limit in limits:
        lo, hi = limit["lower"], limit["upper"]
        if not math.isfinite(lo) or not math.isfinite(hi) or hi - lo <= 2 * margin_rad:
            raise ValueError("joint limits cannot accommodate the observation margin")
        bounds.append((lo + margin_rad, hi - margin_rad))
    result = copy.deepcopy(points)
    for point in result:
        q = point["positions"]
        if (
            point["joint_names"] != names
            or len(q) != len(names)
            or any(type(v) not in (int, float) or not math.isfinite(v) for v in q)
        ):
            raise ValueError("recorded joint identity or position is invalid")
        target = [min(hi, max(lo, v)) for v, (lo, hi) in zip(q, bounds)]
        adjustment = [b - a for a, b in zip(q, target)]
        if max(map(abs, adjustment)) > 0.15:
            raise ValueError(
                "taught pose requires more than 0.15 rad limit correction; inspect joint coordinates"
            )
        point.update(
            recorded_positions=list(q),
            positions=target,
            limit_adjustment_rad=adjustment,
            joint_goal_tolerances=[tolerance_rad] * len(names),
        )
    return result


def observation_envelope(model_xml, info, frames, start, points, recorded):
    """Include inset targets and interpolated joint paths in the reviewed TCP bounds."""
    import xml.etree.ElementTree as ET

    import numpy as np
    from scipy.spatial.transform import Rotation

    from .kinematic_calibration import UrdfChain
    from .tool_geometry import pose_matrix

    root = ET.fromstring(model_xml)
    last = root.find(f"joint[@name='{info['joint_names'][-1]}']")
    if last is None:
        raise ValueError("robot model does not contain the declared joint chain")
    chain = UrdfChain(
        model_xml, base_link=info["base_frame"], tip_link=last.find("child").get("link")
    )
    if chain.names != info["joint_names"]:
        raise ValueError("robot model joint order differs from measured feedback")
    tool = pose_matrix(frames["tool"])
    offsets = np.asarray(info.get("angle_offsets", [0.0] * len(chain.names)))
    q = np.array([start["positions"], *[p["positions"] for p in recorded]])
    predicted = chain.forward(q + offsets) @ tool
    observed = np.array(
        [pose_matrix(start["tcp_pose"]), *[pose_matrix(p["pose"]) for p in recorded]]
    )
    difference = np.linalg.inv(observed) @ predicted
    if (
        np.max(np.linalg.norm(difference[:, :3, 3], axis=1)) > 0.001
        or np.max(Rotation.from_matrix(difference[:, :3, :3]).magnitude()) > 0.002
    ):
        raise ValueError(
            "URDF FK differs from recorded feedback; inspect model, tool and joint offsets"
        )
    targets = np.array([p["positions"] for p in points])
    command_poses = chain.forward(targets + offsets) @ tool
    for point, pose in zip(points, command_poses):
        point["execution_pose"] = dict(
            position=pose[:3, 3].tolist(),
            orientation=Rotation.from_matrix(pose[:3, :3]).as_quat().tolist(),
        )
    samples, previous = [], np.asarray(start["positions"])
    for target in targets:
        count = max(2, int(np.ceil(np.max(np.abs(target - previous)) / 0.015)) + 1)
        samples.extend(np.linspace(previous, target, count))
        previous = target
    path = (chain.forward(np.asarray(samples) + offsets) @ tool)[:, :3, 3]
    positions = np.vstack([observed[:, :3, 3], path])
    return dict(
        workspace_min=(positions.min(axis=0) - 0.02).tolist(),
        workspace_max=(positions.max(axis=0) + 0.02).tolist(),
        model_sha256=chain.sha256,
        path_checks=len(path),
        envelope_scope="recorded TCP and model-checked inset joint segments, plus 0.02 m",
    )


def reproject_recorded_path(model_xml, info, source_frames, frames, recorded):
    """Recompute poses after a model-only change, retaining the original measurements."""
    import hashlib
    import xml.etree.ElementTree as ET

    import numpy as np
    from scipy.spatial.transform import Rotation

    from .kinematic_calibration import UrdfChain
    from .tool_geometry import pose_matrix

    if (
        {k: v for k, v in source_frames.items() if k != "model_sha256"}
        != {k: v for k, v in frames.items() if k != "model_sha256"}
        or not frames.get("model_sha256")
        or frames["model_sha256"] != info.get("model_sha256")
        or frames["model_sha256"] != hashlib.sha256(model_xml).hexdigest()
    ):
        raise ValueError("only an explicitly identified model change can reproject a path")
    names = info["joint_names"]
    if not recorded or any(p["joint_names"] != names for p in recorded):
        raise ValueError("recorded joint identity differs from current robot")
    root = ET.fromstring(model_xml)
    last = root.find(f"joint[@name='{names[-1]}']")
    if last is None:
        raise ValueError("robot model does not contain the declared joint chain")
    chain = UrdfChain(
        model_xml, base_link=info["base_frame"], tip_link=last.find("child").get("link")
    )
    if chain.names != names:
        raise ValueError("robot model joint order differs from measured feedback")
    offsets = np.asarray(info.get("angle_offsets", [0.0] * len(names)))
    poses = chain.forward(np.array([p["positions"] for p in recorded]) + offsets) @ pose_matrix(
        frames["tool"]
    )
    result = copy.deepcopy(recorded)
    for point, pose in zip(result, poses):
        point["source_pose"] = point["pose"]
        point["pose"] = dict(
            position=pose[:3, 3].tolist(),
            orientation=Rotation.from_matrix(pose[:3, :3]).as_quat().tolist(),
        )
        point["pose_source"] = "current model FK from original measured joints"
    return result
