"""Pending image reads must not turn a retired observer into a new fault."""

import threading
import time
from types import SimpleNamespace

import pytest
from robot_calibration_ros.tcp_verification.adapters.m1.scara_probe import Run
from robot_calibration_ros.tcp_verification.session import Job


def run_fixture(tmp_path, usb):
    plan = dict(
        tool=dict(definition=dict(position=[0, 0, 0])),
        position_only=True,
        steps=[],
        generation=1,
        start=[0.1, 0.6, 0.1, 0.2],
        controller_identity=["test", 1, 0],
        board=dict(targets=[]),
        mode="loopback",
    )
    return Run(plan, None, None, None, usb, None, None, tmp_path, lambda: True)


@pytest.mark.parametrize("outcome", ["timeout", "frame"])
def test_inflight_usb_read_after_stop_cannot_publish_or_fault(tmp_path, outcome):
    entered, resume = threading.Event(), threading.Event()

    def read(**_):
        entered.set()
        assert resume.wait(2)
        if outcome == "timeout":
            raise TimeoutError("No fresh USB frame before deadline")
        return SimpleNamespace(sequence=4)

    run = run_fixture(tmp_path, SimpleNamespace(read=read))
    thread = threading.Thread(target=run.observe_usb)
    thread.start()
    try:
        assert entered.wait(1)
        with run.observer_lock:
            run.stopped.set()
    finally:
        resume.set()
        thread.join(1)
    assert not thread.is_alive()
    assert run.fault is None and not run.abort.is_set()
    assert run.overview is None
    assert "observation_failure" not in run.report


def test_live_usb_loss_still_aborts_and_keeps_failure_context(tmp_path):
    def read(**_):
        raise TimeoutError("No fresh USB frame before deadline")

    run = run_fixture(tmp_path, SimpleNamespace(read=read))
    run.overview = SimpleNamespace(sequence=21, received_monotonic=time.monotonic() - 0.5)
    run.phase, run.index = "lift", 7
    run.observe_usb()
    assert run.abort.is_set() and run.fault == "USB: No fresh USB frame before deadline"
    evidence = run.report["observation_failure"]
    assert evidence["source"] == "usb" and evidence["overview_sequence"] == 21
    assert evidence["overview_age_s"] >= 0.5
    assert (evidence["phase"], evidence["index"]) == ("lift", 7)
    assert evidence["motion_completed"] is False


def test_retirement_and_frame_publication_share_the_same_lock(tmp_path):
    publishing, resume = threading.Event(), threading.Event()
    mutex = threading.Lock()

    class PublicationGate:
        def __enter__(self):
            if threading.current_thread() is observer:
                publishing.set()
                assert resume.wait(2)
            mutex.acquire()

        def __exit__(self, *_):
            mutex.release()

    run = run_fixture(tmp_path, SimpleNamespace(read=lambda **_: SimpleNamespace(sequence=1)))
    run.observer_lock = PublicationGate()
    observer = threading.Thread(target=run.observe_usb)
    observer.start()
    try:
        assert publishing.wait(1)
        with run.observer_lock:
            run.stopped.set()
    finally:
        run.stopped.set()
        resume.set()
        observer.join(1)
    assert not observer.is_alive()
    assert run.overview is None and run.fault is None


def test_first_monitor_fault_survives_secondary_usb_error_and_stop(tmp_path):
    run = run_fixture(tmp_path, None)
    assert run.observation_failed("monitor", RuntimeError("Lost USB overview"))
    first = run.report["observation_failure"].copy()
    assert run.observation_failed("usb", TimeoutError("secondary timeout"))
    assert run.fault == "Lost USB overview"
    assert run.report["observation_failure"] == first
    run.stopped.set()
    assert not run.observation_failed("monitor", RuntimeError("late error"))
    assert run.fault == "Lost USB overview" and run.abort.is_set()


def test_motion_completion_does_not_suppress_a_live_camera_fault(tmp_path):
    run = run_fixture(tmp_path, None)
    run.report["motion_completed"] = True
    assert run.observation_failed("usb", RuntimeError("USB disconnected"))
    assert run.abort.is_set() and run.report["status"] != "completed"
    assert run.report["observation_failure"]["motion_completed"] is True
    run.speed_l = run.acc_l = None
    job = Job()
    job.attach(run)
    assert job.status()["motion_completed"] is True


def test_job_does_not_infer_return_from_point_count(tmp_path):
    run = run_fixture(tmp_path, None)
    run.speed_l = run.acc_l = None
    job = Job()
    job.attach(run)
    assert job.status()["motion_completed"] is False


def test_run_finalization_survives_a_read_that_times_out_after_observer_retirement(tmp_path):
    # Exercise Run.run's real thread joins and final result checks. Robot I/O
    # is replaced with explicit lifecycle stubs; no device is opened.
    waiting = threading.Event()
    reads = []

    def read(**_):
        reads.append(True)
        if len(reads) == 1:
            return SimpleNamespace(sequence=1, received_monotonic=time.monotonic())
        waiting.set()
        assert run.stopped.wait(1)
        raise TimeoutError("No fresh USB frame before deadline")

    run = run_fixture(tmp_path, SimpleNamespace(read=read))
    run.watch = lambda: run.stopped.wait(2)
    run.check_board = lambda _: None
    run.begin = lambda: setattr(run, "started", True)
    run.settled = run.state = run.guard

    def rounds():
        assert waiting.wait(1)
        run.report["completed_rounds"] = 1

    def stop():
        with run.observer_lock:
            run.stopped.set()
        run.report.update(stop_confirmed=True, final=run.q, final_generation=run.generation + 1)

    run.run_rounds, run.stop = rounds, stop
    result = run.run()
    assert result["status"] == "completed" and result["stop_confirmed"]
    assert result["position_verified"] is False  # lifecycle fixture, not hardware
    assert "monitor_error" not in result and not run.abort.is_set()
