import copy
import hashlib
import threading
from types import SimpleNamespace

import numpy as np
import pytest
from robot_application_toolkit.ros2_controller import Ros2ManagedControllerMixin
from robot_application_toolkit.sampling import (
    observation_envelope,
    observation_targets,
    reproject_recorded_path,
)


def test_limit_projection_preserves_dragged_positions_and_rejects_large_correction():
    info = dict(
        joint_names=["j1"],
        joint_limits=[dict(lower=-1, upper=1)],
        capabilities=["per_motion_joint_tolerance"],
    )
    points = [dict(joint_names=["j1"], positions=[1.035], timestamp=123)]
    original = copy.deepcopy(points)
    target = observation_targets(points, info)[0]
    assert target["positions"] == [0.9]
    assert target["recorded_positions"] == [1.035]
    assert target["joint_goal_tolerances"] == [0.08]
    assert points == original
    points[0]["positions"] = [1.2]
    with pytest.raises(ValueError, match="0.15"):
        observation_targets(points, info)
    with pytest.raises(ValueError, match="support"):
        observation_targets(original, dict(info, capabilities=[]))


def test_workspace_includes_limit_adjustment_and_checks_model_against_feedback():
    xml = b'<robot name="test"><joint name="j1" type="revolute"><parent link="base"/><child link="tip"/><axis xyz="0 0 1"/></joint></robot>'
    from scipy.spatial.transform import Rotation

    info = dict(
        joint_names=["j1"],
        joint_limits=[dict(lower=-1, upper=1)],
        capabilities=["per_motion_joint_tolerance"],
        base_frame="base",
    )
    frames = {"tool": dict(position=[0.4, 0, 0], orientation=[0, 0, 0, 1])}

    def pose(q):
        return dict(
            position=[0.4 * np.cos(q), 0.4 * np.sin(q), 0],
            orientation=Rotation.from_rotvec([0, 0, q]).as_quat().tolist(),
        )

    recorded = [dict(joint_names=["j1"], positions=[1.035], pose=pose(1.035))]
    points = observation_targets(recorded, info)
    start = dict(positions=[1.0], tcp_pose=pose(1.0))
    bounds = observation_envelope(xml, info, frames, start, points, recorded)
    assert bounds["workspace_max"][0] > start["tcp_pose"]["position"][0] + 0.04
    assert points[0]["execution_pose"]["position"] == pytest.approx(pose(0.9)["position"])
    revised = xml.replace(b"<axis", b'<origin xyz="0.01 0 0" rpy="0 0 0.02"/><axis')
    digest = hashlib.sha256(revised).hexdigest()
    current_frames = dict(frames, model_sha256=digest)
    current_info = dict(info, model_sha256=digest)
    original = copy.deepcopy(recorded)
    reprojected = reproject_recorded_path(revised, current_info, frames, current_frames, recorded)
    assert recorded == original
    assert reprojected[0]["positions"] == recorded[0]["positions"]
    assert reprojected[0]["source_pose"] == recorded[0]["pose"]
    expected = pose(1.055)
    expected["position"][0] += 0.01
    np.testing.assert_allclose(reprojected[0]["pose"]["position"], expected["position"], atol=1e-12)
    np.testing.assert_allclose(
        reprojected[0]["pose"]["orientation"], expected["orientation"], atol=1e-12
    )
    for changed in (dict(current_frames, revision=1), dict(current_frames, model_sha256="wrong")):
        with pytest.raises(ValueError, match="model change"):
            reproject_recorded_path(revised, current_info, frames, changed, recorded)
    start["tcp_pose"]["position"][0] += 0.01
    with pytest.raises(ValueError, match="FK differs"):
        observation_envelope(xml, info, frames, start, points, recorded)


@pytest.fixture
def controller():
    c = Ros2ManagedControllerMixin()
    c._lock = threading.RLock()
    c.model = SimpleNamespace(names=["j1"])
    c.joint_goal_tolerances = np.array([0.01])
    c.goal_velocity_tolerance, c.goal_timeout = 0.02, 5.0
    c._epoch = 0
    c._ready = lambda: {}
    c._prepare = lambda: ([0], c._epoch)
    c.planner = SimpleNamespace(
        movej=lambda start, q, duration: SimpleNamespace(duration=duration, positions=[start, q])
    )
    calls = []

    def trajectory(plan, tolerance, speed, timeout):
        calls.append((list(tolerance), speed, timeout))
        return object(), object()

    c.backend = SimpleNamespace(
        trajectory_controller="trajectory",
        position_controller="position",
        select=lambda _: None,
        trajectory=trajectory,
    )
    return c, calls


def test_observation_goal_tolerance_is_per_request_and_keeps_velocity_timeout(controller):
    c, calls = controller
    result = c.movej([0.2], 2, joint_goal_tolerances=[0.08])
    assert result["joint_goal_tolerances"] == [0.08]
    assert calls == [([0.08], 0.02, 5.0)]
    np.testing.assert_array_equal(c.joint_goal_tolerances, [0.01])
    result = c.movej([0.1], 2)
    assert result["joint_goal_tolerances"] == [0.01]
    assert calls[-1] == ([0.01], 0.02, 5.0)


@pytest.mark.parametrize(
    "tolerances,duration",
    [
        ([0.11], 2),
        ([0], 2),
        ([float("nan")], 2),
        ([True], 2),
        ([0.08, 0.08], 2),
        ([0.08], 0),
        ([0.08], None),
    ],
)
def test_invalid_observation_requests_do_not_submit(controller, tolerances, duration):
    c, calls = controller
    with pytest.raises(ValueError, match="per-motion"):
        c.movej([0.2], duration, joint_goal_tolerances=tolerances)
    assert calls == []
