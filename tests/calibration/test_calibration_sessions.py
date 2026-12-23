"""Intrinsic sessions need a moving board, not a fictional stationary robot."""

import json
import time
from pathlib import Path

import cv2
import numpy as np
import pytest
from robot_calibration.sessions import (
    CalibrationSessions,
    calibration_readiness,
    validate_capture_state,
)

TOOLKIT = Path(__file__).resolve().parents[2] / "third_party/camera_calibration_toolkit"
PATTERN = {
    "pattern_id": "standard_chessboard",
    "parameters": {"width": 8, "height": 6, "square_size": 0.02},
}


def test_readiness_counts_rejected_views_separately_and_keeps_splits():
    samples = [dict(split="fit") for _ in range(15)] + [dict(split="validation") for _ in range(3)]
    samples += (
        [
            dict(split="fit", calibration_usable=False, rejection_reason="board_not_visible")
            for _ in range(10)
        ]
        + [
            dict(split="validation", calibration_usable=False, rejection_reason="board_not_visible")
            for _ in range(3)
        ]
        + [
            dict(
                split="fit", calibration_usable=False, rejection_reason="insufficient_board_corners"
            )
            for _ in range(5)
        ]
    )
    before = json.dumps(samples)
    result = calibration_readiness(dict(samples=samples))
    assert (result["collected"], result["usable_fit"], result["usable_validation"]) == (36, 15, 3)
    assert result["excluded"] == 18
    assert result["rejection_counts"] == dict(board_not_visible=13, insufficient_board_corners=5)
    assert result["ready"] and json.dumps(samples) == before
    assert result["policy"] == "all_captured_images"
    assert calibration_readiness(dict(samples=[samples[-1]]))["ready"]
    assert not calibration_readiness(dict(samples=[]))["ready"]


def test_intrinsic_has_no_robot_or_pose_and_rejects_repeated_images(tmp_path):
    store = CalibrationSessions(tmp_path, TOOLKIT, "sim")
    session = store.create(
        robot_id=None, camera_id="fixed", pattern=PATTERN, calibration_mode="intrinsic", frames=None
    )
    arguments = dict(
        image=np.zeros((80, 100, 3), np.uint8),
        before=None,
        after=None,
        observation=dict(found=True, count=48, pattern_sha256=session["pattern_sha256"]),
        timestamp=time.time(),
        split="fit",
    )
    sample = store.append(session["id"], **arguments)
    assert sample["end_to_base"] is None and sample["after"] is None
    assert session["robot_id"] is None and session["frames"] is None
    with pytest.raises(ValueError, match="duplicate"):
        store.append(session["id"], **arguments)
    with pytest.raises(ValueError, match="manual board"):
        store.replay_plan(session["id"], None, workspace_min=[0, 0, 0], workspace_max=[1, 1, 1])


def test_handeye_still_requires_robot_identity(tmp_path):
    store = CalibrationSessions(tmp_path, TOOLKIT, "sim")
    with pytest.raises(ValueError, match="requires a declared robot"):
        store.create(
            robot_id=None,
            camera_id="wrist",
            pattern=PATTERN,
            calibration_mode="eye_in_hand",
            frames=None,
        )


def test_unobserved_images_are_submitted_and_rejected_by_native_detection(tmp_path):
    store = CalibrationSessions(tmp_path, TOOLKIT, "sim")
    session = store.create(
        robot_id=None, camera_id="fixed", pattern=PATTERN, calibration_mode="intrinsic", frames=None
    )
    arguments = dict(
        image=np.zeros((80, 100, 3), np.uint8),
        before=None,
        after=None,
        observation=dict(found=False, count=0, pattern_sha256=session["pattern_sha256"]),
        timestamp=time.time(),
        split="fit",
    )
    with pytest.raises(ValueError, match="16 detected"):
        store.append(session["id"], **arguments)
    sample = store.append(session["id"], **arguments, rejection_reason="board_not_visible")
    assert sample["calibration_usable"] is False
    assert sample["rejection_reason"] == "board_not_visible"
    assert (store.directory(session["id"]) / sample["image"]).is_file()
    with pytest.raises(ValueError, match="Pattern detection failed"):
        store.solve(session["id"])
    assert store.read(session["id"])["events"][-1]["kind"] == "solve_failed"


def test_solve_uses_all_images_and_redetects_instead_of_trusting_capture_flags(tmp_path):
    directory = TOOLKIT / "sample_data/eye_in_hand_test_data"
    pattern = json.loads((directory / "chessboard_config.json").read_text())
    store = CalibrationSessions(tmp_path, TOOLKIT, "sim")
    session = store.create(
        robot_id=None, camera_id="fixed", pattern=pattern, calibration_mode="intrinsic", frames=None
    )
    images = [cv2.imread(str(p)) for p in sorted(directory.glob("*.jpg"))[:6]]
    images.append(np.zeros_like(images[0]))
    for i, image in enumerate(images):
        store.append(
            session["id"],
            image=image,
            before=None,
            after=None,
            observation=dict(found=False, count=0, pattern_sha256=session["pattern_sha256"]),
            timestamp=time.time(),
            split="validation" if i < 3 else "fit",
            rejection_reason="board_not_visible",
        )
    before = store.read(session["id"])["samples"]
    result = store.solve(session["id"])
    assert result["status"] == "computed"
    assert result["minimum_fit_views"] is None and result["use_all_views"]
    assert result["fit_ids"] == [s["id"] for s in before]
    assert result["source_splits"] == {s["id"]: s["split"] for s in before}
    assert result["validation_ids"] == result["validation"] == []
    assert not result["independent_validation"] and not result["accepted"]
    assert result["detected_fit_ids"] == [s["id"] for s in before[:-1]]
    assert result["not_detected_ids"] == [before[-1]["id"]]
    assert result["acquisition_summary"]["submitted"] == 7
    assert result["acquisition_summary"]["usable"] == 6
    assert len(result["acquisition_summary"]["capture_warnings"]) == 7
    assert store.read(session["id"])["samples"] == before
    (store.directory(session["id"]) / before[-1]["image"]).write_bytes(b"tampered")
    with pytest.raises(ValueError, match="image changed"):
        store.solve(session["id"])


def test_session_summaries_cache_only_unchanged_files(tmp_path, monkeypatch):
    store = CalibrationSessions(tmp_path, TOOLKIT, "sim")
    session = store.create(
        robot_id=None, camera_id="fixed", pattern=PATTERN, calibration_mode="intrinsic", frames=None
    )
    first = store.list()
    first[0]["name"] = "caller mutation"
    original = store.read
    reads = []

    def read(identity):
        reads.append(identity)
        return original(identity)

    monkeypatch.setattr(store, "read", read)
    assert store.list()[0]["name"] == session["name"]
    assert store.list()[0]["event_count"] == 0
    assert reads == []
    # A separate writer must invalidate the cached summary too.
    writer = CalibrationSessions(tmp_path, TOOLKIT, "sim")
    writer.event(session["id"], "updated", {"recorded_positions": [[0] * 6] * 10000})
    summary = store.list()[0]
    assert summary["event_count"] == 1 and "events" not in summary
    assert len(json.dumps(summary)) < 2000
    assert store.read(session["id"])["events"][0]["kind"] == "updated"
    assert reads == [session["id"], session["id"]]
    path = store.directory(session["id"]) / "session.json"
    path.write_text("broken")
    assert store.list() == []
    path.unlink()
    assert store.list() == []


def released_state():
    return dict(
        backend="hardware",
        connected=True,
        errors=[],
        feedback_age=0.01,
        mode="physical_teach_released",
        command_ready=False,
        physical_teach=dict(active=False, pending=True, generation=3),
        velocities=[0.0] * 6,
        tcp_pose=dict(position=[0.2, 0, 0.4], orientation=[0, 0, 0, 1]),
        frames={"revision": 1},
    )


def test_released_physical_teaching_can_be_sampled_without_restoring_control(tmp_path):
    before = released_state()
    store = CalibrationSessions(tmp_path, TOOLKIT, "hardware")
    session = store.create(
        robot_id="arm",
        camera_id="wrist",
        pattern=PATTERN,
        calibration_mode="eye_in_hand",
        frames=before["frames"],
    )
    sample = store.append(
        session["id"],
        image=np.zeros((80, 100, 3), np.uint8),
        before=before,
        after=released_state(),
        timestamp=time.time(),
        split="fit",
        observation=dict(found=True, count=48, pattern_sha256=session["pattern_sha256"]),
    )
    assert sample["before"]["physical_teach"]["pending"] is True
    assert sample["after"]["command_ready"] is False
    assert sample["end_to_base"][2][3] == 0.4

    after = released_state()
    after["physical_teach"]["generation"] += 1
    with pytest.raises(ValueError, match="physical teaching state changed"):
        store.append(
            session["id"],
            image=np.ones((80, 100, 3), np.uint8),
            before=before,
            after=after,
            timestamp=time.time(),
            split="fit",
            observation=dict(found=True, count=48, pattern_sha256=session["pattern_sha256"]),
        )


@pytest.mark.parametrize(
    "changes",
    [
        {"mode": "physical_teach"},
        {"physical_teach": {"active": True, "pending": True}},
        {"physical_teach": {"pending": True}},
        {"physical_teach": {"active": False, "pending": False}},
        {"command_ready": True},
        {"mode": "freedrive"},
        {"mode": "idle", "freedrive": {"active": True}},
        {"mode": "movej"},
        {"velocities": [0.021] * 6},
        {"velocities": []},
        {"velocities": [float("nan")] * 6},
        {"feedback_age": 0.2},
        {"feedback_age": float("nan")},
        {"connected": False},
        {"errors": ["fault"]},
    ],
)
def test_passive_capture_still_rejects_active_teaching_movement_and_stale_feedback(changes):
    with pytest.raises(ValueError, match="fresh stationary"):
        validate_capture_state({**released_state(), **changes}, "hardware")
