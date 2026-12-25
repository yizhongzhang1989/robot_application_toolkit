"""The completion check must observe after hold, and retain failed evidence."""

import json
import time
from types import SimpleNamespace

import numpy as np
import pytest
from robot_calibration_ros.tcp_verification import acquisition as field
from robot_calibration_ros.tcp_verification.board import BoardObservationUnstable
from test_sequence_execution import run_fixture


def test_fresh_but_pre_stop_image_is_not_used_for_completion():
    now = time.monotonic()
    barrier = now - 0.01
    pending = iter(
        [
            SimpleNamespace(sequence=4, received_monotonic=barrier - 0.05),
            *(
                SimpleNamespace(sequence=i, received_monotonic=barrier + 0.001 * i)
                for i in range(5, 10)
            ),
        ]
    )
    cursors = []

    def read(**kwargs):
        cursors.append(kwargs["after_sequence"])
        return next(pending)

    frames = field.sample_after(SimpleNamespace(read=read), barrier, lambda: None)
    assert [f.sequence for f in frames] == list(range(5, 10))
    assert cursors == [0, 4, 5, 6, 7, 8]


def test_post_stop_acquisition_is_bounded_and_cancelable(monkeypatch):
    clock = [100.0]
    monkeypatch.setattr(field.time, "monotonic", lambda: clock[0])

    def missing(**kwargs):
        clock[0] += kwargs["timeout_s"]
        raise TimeoutError("no new image")

    source = SimpleNamespace(read=missing)
    with pytest.raises(TimeoutError, match="已收到 0/5"):
        field.sample_after(source, 100.0, lambda: None, timeout_s=0.5)
    assert clock[0] == pytest.approx(100.5)

    def cancel():
        raise RuntimeError("cancel requested")

    with pytest.raises(RuntimeError, match="cancel requested"):
        field.sample_after(source, 100.5, cancel)


@pytest.mark.parametrize("failure", [None, "scatter", "shift", "settle", "unsettled"])
def test_completion_saves_frames_and_exact_failure_stage_without_retrying_shift(tmp_path, failure):
    run, _ = run_fixture(tmp_path)
    calls = []
    counter = [0]

    def read(**kwargs):
        counter[0] += 1
        return SimpleNamespace(
            sequence=counter[0],
            received_monotonic=time.monotonic(),
            received_at_unix=time.time(),
            connection_id=1,
            image=np.zeros((12, 12, 3), np.uint8),
        )

    def freeze(frames):
        calls.append("freeze")
        assert len(frames) == 5
        if failure == "scatter":
            raise ValueError("batch scatter 0.685 mm exceeds 0.500 mm")
        if failure == "unsettled" or (failure == "settle" and calls.count("freeze") == 1):
            raise BoardObservationUnstable("batch scatter 0.685 mm exceeds 0.500 mm")
        return {"synthetic_observation": True}

    def compare(*_):
        calls.append("compare")
        if failure == "shift":
            raise ValueError("stable board shift 0.685 mm exceeds 0.500 mm")
        return 0.0001

    run.cameras = {"top": SimpleNamespace(read=read)}
    run.board = SimpleNamespace(freeze=freeze, check_reviewed=compare)
    failed = failure in ("scatter", "shift", "unsettled")
    if failed:
        with pytest.raises(RuntimeError, match="0.685 mm exceeds 0.500 mm"):
            run.verify_final_board()
    else:
        run.verify_final_board()
    batches = 5 if failure == "unsettled" else 2 if failure == "settle" else 1
    assert counter[0] == 5 * batches
    record = json.loads((tmp_path / "completion-check.json").read_text())
    assert len(record["attempts"]) == batches
    assert record["status"] == ("failed" if failed else "passed")
    unstable = failure in ("scatter", "unsettled")
    assert record["stage"] == ("frame_consistency" if unstable else "reviewed_board")
    assert calls == ["freeze"] * batches + ([] if unstable else ["compare"])
    images = [f for attempt in record["attempts"] for f in attempt["frames"]]
    assert all(f["source_monotonic"] > record["not_before_monotonic"] for f in images)
    assert all((tmp_path / f["image"]).is_file() for f in images)
    assert len({f["sequence"] for f in images}) == batches * 5
    assert (tmp_path / "completion-board.json").exists() is not unstable
