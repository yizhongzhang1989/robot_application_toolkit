"""Raw scans retain measured stationary evidence without inventing a detected board."""

import copy
import time

import numpy as np
import pytest
from industry_cv.core import Frame
from robot_calibration.scan_sessions import ScanSessions


def state():
    return dict(
        backend="simulation",
        connected=True,
        errors=[],
        mode="idle",
        feedback_age=0.01,
        velocities=[0.0, 0.0],
        positions=[0.1, 0.2],
        joint_names=["first", "second"],
        tcp_pose=dict(position=[0.2, 0.0, 0.4], orientation=[0.0, 0.0, 0.0, 1.0]),
        frames={"revision": 1},
        control_lease={"active": False, "owner": None},
    )


def test_scan_is_board_free_and_preserves_frame_and_measured_joint_identity(tmp_path):
    store = ScanSessions(tmp_path, "sim")
    before = state()
    session = store.create(robot_id="arm", camera_id="camera", frames=before["frames"])
    frame = Frame(np.zeros((40, 60, 3), np.uint8), 42, time.time(), time.monotonic(), 3)
    sample = store.append(session["id"], frame=frame, before=before, after=before, split="fit")
    assert sample["after"]["positions"] == [0.1, 0.2]
    assert sample["sequence"] == 42 and sample["connection_id"] == 3
    assert "observation" not in sample and "pattern" not in session
    assert (store.directory(session["id"]) / sample["image"]).is_file()
    assert ScanSessions(tmp_path, "sim").read(session["id"])["sample_count"] == 1
    assert ScanSessions(tmp_path, "hardware").list() == []
    with pytest.raises(ValueError, match="duplicate"):
        store.append(session["id"], frame=frame, before=before, after=before, split="validation")


@pytest.mark.parametrize("change", ["motion", "owner", "frames", "joints", "generation", "stale"])
def test_scan_rejects_changed_or_unstable_capture_without_creating_sample(tmp_path, change):
    store = ScanSessions(tmp_path, "sim")
    before, after = state(), state()
    session = store.create(robot_id="arm", camera_id="camera", frames=before["frames"])
    if change == "motion":
        after["tcp_pose"]["position"][0] += 0.001
    elif change == "owner":
        after["control_lease"]["owner"] = "foreign"
    elif change == "frames":
        after["frames"]["revision"] += 1
    elif change == "joints":
        after["joint_names"].reverse()
    elif change == "generation":
        after["physical_teach"] = {"generation": 2}
    else:
        after["feedback_age"] = 0.21
    original = copy.deepcopy(before)
    frame = Frame(np.zeros((40, 60, 3), np.uint8), 1, time.time(), time.monotonic(), 1)
    with pytest.raises(ValueError):
        store.append(session["id"], frame=frame, before=before, after=after, split="fit")
    assert before == original
    assert store.read(session["id"])["samples"] == []
    assert not list(store.directory(session["id"]).glob("*.png"))
