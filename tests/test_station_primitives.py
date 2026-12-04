import math
import threading

import pytest
from robot_application_toolkit.control_lease import ControlLease, control_scope
from robot_application_toolkit.effort import calibrate_effort, classify_effort


def test_lease_is_exclusive_and_expiration_latches_old_producers():
    now = [0.0]
    lease = ControlLease(clock=lambda: now[0])
    lease.require()
    acquired = lease.acquire("station", 1)
    with pytest.raises(RuntimeError):
        lease.require()
    with control_scope(acquired["token"]):
        lease.require()
        now[0] = 0.75
        lease.renew(1)
    now[0] = 1.8
    with control_scope(acquired["token"]), pytest.raises(RuntimeError):
        lease.require()
    with pytest.raises(RuntimeError):
        lease.acquire("station", 1)
    assert lease.take_expiration()
    assert not lease.take_expiration()
    with pytest.raises(RuntimeError):
        lease.require()
    new = lease.acquire("station", 1)
    with control_scope(new["token"]):
        lease.release()
    lease.require()
    with control_scope(new["token"]), pytest.raises(RuntimeError):
        lease.require()


def test_control_identity_does_not_leak_to_another_producer_thread():
    lease = ControlLease()
    token = lease.acquire("owner", 1)["token"]
    errors = []

    def other_producer():
        try:
            lease.require()
        except RuntimeError:
            errors.append("rejected")

    with control_scope(token):
        worker = threading.Thread(target=other_producer)
        worker.start()
        worker.join()
    assert errors == ["rejected"]


def test_effort_must_separate_and_stay_inside_observed_ranges():
    calibration = calibrate_effort([0.1] * 10, [-0.8] * 10, 0.05)
    assert classify_effort([-0.81] * 10, calibration) == "attached"
    assert classify_effort([0.1] * 10, calibration) == "empty"
    assert classify_effort([-4] * 10, calibration) == "uncertain"
    with pytest.raises(ValueError):
        calibrate_effort([0.1] * 10, [0.15] * 10, 0.1)


def test_external_stop_revokes_ownership_but_owner_pause_does_not():
    lease = ControlLease()
    token = lease.acquire("station", 3)["token"]
    with control_scope(token):
        lease.external_stop()
        lease.renew(3)
    lease.external_stop()
    assert lease.snapshot()["expired"]
    with control_scope(token), pytest.raises(RuntimeError):
        lease.renew(3)
    with pytest.raises(RuntimeError):
        lease.require()


def test_pivot_solves_offset_in_existing_tcp_and_rejects_no_rotation():
    np = pytest.importorskip("numpy")
    from robot_application_toolkit.tool_geometry import fit_pivot, pose_matrix, tool_point

    offset, pivot = np.array([0.015, -0.009, 0.043]), np.array([0.3, 0.1, 0.05])
    poses = []
    for axis, angle in [(0, 0), (0, 0.5), (1, -0.6), (2, 0.4), (1, 0.7)]:
        quaternion = [0, 0, 0, math.cos(angle / 2)]
        quaternion[axis] = math.sin(angle / 2)
        pose = {"position": [0, 0, 0], "orientation": quaternion}
        pose["position"] = (pivot - pose_matrix(pose)[:3, :3] @ offset).tolist()
        poses.append(pose)
    fitted = fit_pivot(poses)
    assert fitted["offset_m"] == pytest.approx(offset)
    assert tool_point(poses[0], fitted["offset_m"]) == pytest.approx(pivot)
    with pytest.raises(ValueError):
        fit_pivot([poses[0]] * 4)


def test_orientation_increments_respect_base_and_tool_frames():
    np = pytest.importorskip("numpy")
    from robot_application_toolkit.tool_geometry import pose_matrix, rotate_orientation

    initial = [math.sin(0.2), 0, 0, math.cos(0.2)]
    delta = [0, 0, 0.3]

    def matrix(q):
        return pose_matrix({"position": [0, 0, 0], "orientation": q})[:3, :3]

    increment = matrix(rotate_orientation([0, 0, 0, 1], delta))
    np.testing.assert_allclose(
        matrix(rotate_orientation(initial, delta)), increment @ matrix(initial), atol=1e-12
    )
    np.testing.assert_allclose(
        matrix(rotate_orientation(initial, delta, frame="tool")),
        matrix(initial) @ increment,
        atol=1e-12,
    )
