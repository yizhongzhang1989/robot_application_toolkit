import copy
import json
import multiprocessing
import os

import pytest
from robot_calibration.experiments import motion_guard


@pytest.fixture
def acquisition():
    """Only sampler integration needs optional camera and robot dependencies."""
    pytest.importorskip("industry_cv")
    pytest.importorskip("robot_application_toolkit.tool_geometry")
    from robot_calibration.experiments import acquisition

    return acquisition


class Robot:
    url = "http://test.invalid"
    control_token = "test-token"

    def __init__(self):
        self.values = {motion_guard.SETTING: None, "unrelated": 42}
        self.revision = 1
        self.state_value = {
            "mode": "idle",
            "connected": True,
            "enabled": True,
            "command_ready": True,
            "feedback_age": 0.01,
            "errors": [],
            "target_positions": [0.1] * 6,
            "motion": None,
            "extra": {
                "driver": {
                    "mode": "mit",
                    "mit_ready": True,
                    "last_error": "",
                    "mit_target": [0.1] * 6,
                    "mit_target_velocity": [0.0] * 6,
                    "mit_target_torque": [0.0] * 6,
                },
                "position_integral": {"bias": [0.0] * 6},
                "motor_mapping": {"offset": [0.0] * 6},
            },
            "frames": {},
            "gripper": {"connected": True, "width": 0.002},
            "tcp_pose": {"position": [0.3, 0, 0.05], "orientation": [0, 0, 0, 1]},
            "control_lease": {"active": True, "owner": "test"},
            "motor_velocity_guard": {
                "available": True,
                "armed": False,
                "ready": False,
                "generation": 7,
                "limit_rad_s": None,
                "event": None,
            },
        }
        self.actions = []
        self.response_lost = False
        self.reject_request = False
        self.ready = True

    def state(self):
        return copy.deepcopy(self.state_value)

    def settings(self):
        return {"revision": self.revision, "values": copy.deepcopy(self.values)}

    def configure_settings(self, changes, revision=None):
        assert revision == self.revision
        self.actions.append(("configure", changes.copy()))
        if self.reject_request:
            raise TimeoutError("request not applied")
        limit = changes[motion_guard.SETTING]
        self.values.update(changes)
        self.revision += 1
        guard = self.state_value["motor_velocity_guard"]
        guard.update(
            armed=limit is not None, ready=limit is not None and self.ready, limit_rad_s=limit
        )
        if limit is not None:
            guard["generation"] += 1
            guard["event"] = None
        elif self.state_value["mode"] in {"fault", "idle"}:
            # The backend retains diagnostics after disarming; the controller
            # clears its own latched error and returns to idle.
            self.state_value.update(mode="idle", errors=[])
        if self.response_lost:
            self.response_lost = False
            raise TimeoutError("response lost after apply")
        return self.settings()

    def acquire_control(self, owner, _ttl):
        self.state_value["control_lease"] = {"active": True, "owner": owner}

    def renew_control(self, _ttl):
        pass

    def stop(self):
        self.actions.append(("stop",))
        # A latched motor event keeps mode=fault even after stop.

    def release_control(self):
        assert self.values[motion_guard.SETTING] is None
        self.actions.append(("release",))
        self.state_value["control_lease"]["active"] = False

    def __enter__(self):
        return self

    def __exit__(self, *_):
        pass


@pytest.fixture
def clock(monkeypatch):
    now = [0.0]
    monkeypatch.setattr(motion_guard.time, "monotonic", lambda: now[0])
    monkeypatch.setattr(motion_guard.time, "time", lambda: now[0])
    monkeypatch.setattr(
        motion_guard.time, "sleep", lambda seconds: now.__setitem__(0, now[0] + seconds)
    )
    return now


@pytest.fixture
def guarded(clock):
    robot, report, saved = Robot(), {}, []
    guard = motion_guard.MotorVelocityGuard(
        0.15, "test", report, lambda: saved.append(copy.deepcopy(report))
    )
    return robot, guard, report, saved


@pytest.mark.parametrize("applied", [False, True])
def test_unknown_request_outcome_is_reconciled_without_retry(guarded, applied):
    robot, guard, report, saved = guarded
    robot.response_lost = applied
    robot.reject_request = not applied
    with pytest.raises(TimeoutError):
        guard.arm(robot)
    assert saved[0]["motor_velocity_guard"]["status"] == "arming"
    assert saved[0]["motor_velocity_guard"]["restore_required"]
    guard.finish(robot)
    record = report["motor_velocity_guard"]
    assert record["status"] == ("restored" if applied else "not_applied")
    assert not record["restore_required"]
    assert len(robot.actions) == (2 if applied else 1)
    assert record["post_stop"][-1]["received_unix"] - record["post_stop"][0]["received_unix"] >= 5


@pytest.mark.parametrize("mode", ["fault", "idle"])
def test_event_is_preserved_before_clear_and_other_settings_are_unchanged(guarded, mode):
    robot, guard, report, saved = guarded
    guard.arm(robot)
    event = {
        "motor_index": 3,
        "velocity_rad_s": -0.151,
        "limit_rad_s": 0.15,
        "reason": "motor velocity exceeds configured limit",
        "generation": guard.generation,
    }
    robot.state_value["motor_velocity_guard"]["event"] = event
    robot.state_value.update(
        mode=mode,
        errors=["Motor velocity guard: " + event["reason"]],
        motion={"id": "aborted-motion", "status": "aborted", "velocity_guard": event},
    )
    with pytest.raises(motion_guard.GuardFault):
        guard.check(robot.state())
    guard.finish(robot)
    record = report["motor_velocity_guard"]
    assert record["failure_monitor"]["event"] == event
    assert record["before_restore"]["motor_velocity_guard"]["event"] == event
    assert any(v["motor_velocity_guard"].get("before_restore") for v in saved)
    assert record["status"] == "restored" and robot.values["unrelated"] == 42
    assert robot.state_value["mode"] == "idle"
    assert robot.state_value["motion"]["status"] == "aborted"
    assert robot.state_value["motor_velocity_guard"]["event"] == event
    # A new explicitly started run can arm a fresh generation despite the old
    # inactive diagnostic event; it cannot inherit that event as a live fault.
    next_guard = motion_guard.MotorVelocityGuard(0.15, "test", {}, lambda: None)
    next_guard.arm(robot)
    assert next_guard.generation == guard.generation + 1
    next_guard.finish(robot)


@pytest.mark.parametrize(
    "change",
    [
        "unrelated_fault",
        "extra_error",
        "other_event",
        "moving",
        "velocity",
        "torque",
        "missing_driver",
        "driver_error",
        "freedrive",
        "operation",
        "probe",
        "damping",
    ],
)
@pytest.mark.parametrize("mode", ["fault", "idle"])
def test_fault_cleanup_requires_our_event_and_stopped_commands(guarded, change, mode):
    robot, guard, report, _ = guarded
    guard.arm(robot)
    state = robot.state_value
    event = {"reason": "velocity", "generation": guard.generation}
    state["motor_velocity_guard"]["event"] = event
    state.update(mode=mode, errors=["Motor velocity guard: velocity"])
    if change == "unrelated_fault":
        state["errors"] = ["driver fault"]
    elif change == "extra_error":
        state["errors"].append("driver fault")
    elif change == "other_event":
        event["generation"] -= 1
    elif change == "moving":
        state["motion"] = {"id": "running-motion", "status": "running"}
    elif change in ("velocity", "torque"):
        state["extra"]["driver"]["mit_target_" + change][3] = 0.001
    elif change == "missing_driver":
        del state["extra"]["driver"]
    elif change == "driver_error":
        state["extra"]["driver"]["last_error"] = "driver fault"
    elif change == "freedrive":
        state["freedrive"] = {"active": True}
    elif change == "operation":
        state["operation"] = {"id": "exclusive-operation"}
    elif change == "probe":
        state["holding_probe"] = {"active": True}
    else:
        state["holding_damping"] = {"requires_restore": True}
    with pytest.raises(motion_guard.GuardFault):
        guard.finish(robot)
    assert len(robot.actions) == 1
    assert report["motor_velocity_guard"]["restore_required"]


def test_plain_backend_null_optional_operations_allow_owned_cleanup(guarded):
    robot, guard, report, _ = guarded
    robot.state_value.update(holding_probe=None, holding_damping=None)
    del robot.state_value["extra"]["position_integral"]
    del robot.state_value["extra"]["motor_mapping"]
    guard.arm(robot)
    robot.stop()
    guard.finish(robot)
    assert report["motor_velocity_guard"]["status"] == "restored"
    assert robot.values[motion_guard.SETTING] is None
    assert robot.state_value["target_positions"] == [0.1] * 6


def test_cleanup_waits_when_restored_settings_precede_ros_state(guarded, monkeypatch):
    robot, guard, report, _ = guarded
    guard.arm(robot)
    stale = robot.state()
    original_state = robot.state
    stale_reads = []

    def state():
        if robot.values[motion_guard.SETTING] is None and len(stale_reads) < 2:
            stale_reads.append(True)
            return copy.deepcopy(stale)
        return original_state()

    monkeypatch.setattr(robot, "state", state)
    guard.finish(robot)
    assert len(stale_reads) == 2
    assert report["motor_velocity_guard"]["status"] == "restored"
    assert [action[1] for action in robot.actions] == [
        {motion_guard.SETTING: 0.15},
        {motion_guard.SETTING: None},
    ]


@pytest.mark.parametrize("when", ["during_observation", "after_clear"])
@pytest.mark.parametrize("field", ["nominal", "actuator", "bias", "mapping", "frames", "motion"])
def test_restoration_never_accepts_changed_hold_commands(guarded, monkeypatch, when, field):
    robot, guard, report, _ = guarded
    guard.arm(robot)
    original_state = robot.state
    calls = 0

    def state():
        nonlocal calls
        calls += 1
        result = original_state()
        if (when == "during_observation" and calls > 2) or (
            when == "after_clear" and not result["motor_velocity_guard"]["armed"]
        ):
            if field == "nominal":
                result["target_positions"][0] += 0.001
            elif field == "actuator":
                result["extra"]["driver"]["mit_target"][0] += 0.001
            elif field == "bias":
                result["extra"]["position_integral"]["bias"][0] += 0.001
            elif field == "mapping":
                result["extra"]["motor_mapping"]["offset"][0] += 0.001
            elif field == "frames":
                result["frames"] = {"revision": 99}
            else:
                result["motion"] = {"id": "other-motion", "status": "aborted"}
        return result

    monkeypatch.setattr(robot, "state", state)
    with pytest.raises(motion_guard.GuardFault, match="held commands changed"):
        guard.finish(robot)
    assert len(robot.actions) == (1 if when == "during_observation" else 2)
    assert report["motor_velocity_guard"]["restore_required"]


def test_restore_response_loss_is_confirmed_by_reads_without_second_write(guarded):
    robot, guard, report, _ = guarded
    guard.arm(robot)
    robot.response_lost = True
    guard.finish(robot)
    assert len(robot.actions) == 2
    assert report["motor_velocity_guard"]["status"] == "restored"
    assert "response lost" in report["motor_velocity_guard"]["restore_request_error"]


@pytest.mark.parametrize("change", ["owner", "generation", "settings", "feedback"])
def test_changed_owner_monitor_or_state_is_never_overwritten(guarded, change):
    robot, guard, report, _ = guarded
    guard.arm(robot)
    if change == "owner":
        robot.state_value["control_lease"]["owner"] = "external"
    elif change == "generation":
        robot.state_value["motor_velocity_guard"]["generation"] += 1
    elif change == "settings":
        robot.values["unrelated"] += 1
    else:
        robot.state_value["feedback_age"] = 1
    with pytest.raises(motion_guard.GuardFault):
        guard.finish(robot)
    assert len(robot.actions) == 1 and report["motor_velocity_guard"]["restore_required"]


def test_missing_fresh_motor_acknowledgement_prevents_activation(guarded):
    robot, guard, report, _ = guarded
    robot.ready = False
    with pytest.raises(motion_guard.GuardFault, match="fresh motor frames"):
        guard.arm(robot)
    assert not guard.active
    guard.finish(robot)
    assert report["motor_velocity_guard"]["status"] == "restored"


def test_arm_waits_for_ros_generation_without_reusing_its_historical_event(guarded, monkeypatch):
    robot, guard, report, saved = guarded
    previous = robot.state()
    previous["motor_velocity_guard"]["event"] = {"generation": 7, "reason": "old event"}
    state = robot.state
    delayed = [previous]

    def receive():
        if guard.attempted and delayed:
            return delayed.pop()
        return state()

    monkeypatch.setattr(robot, "state", receive)
    guard.arm(robot)
    assert guard.active and guard.generation == 8
    assert len(robot.actions) == 1
    assert any(
        s["motor_velocity_guard"].get("arming_monitor", {}).get("generation") == 7 for s in saved
    )
    assert report["motor_velocity_guard"]["arming_monitor"]["generation"] == 8


def test_old_ros_generation_never_authorizes_motion(guarded, monkeypatch):
    robot, guard, _, _ = guarded
    previous = robot.state()
    monkeypatch.setattr(robot, "state", lambda: copy.deepcopy(previous))
    with pytest.raises(motion_guard.GuardFault, match="fresh motor frames"):
        guard.arm(robot)
    assert not guard.active and len(robot.actions) == 1


@pytest.mark.parametrize("conflict", ["event", "another_generation"])
def test_current_or_superseding_monitor_failure_is_not_treated_as_ros_delay(
    guarded, monkeypatch, conflict
):
    robot, guard, _, _ = guarded
    configure = robot.configure_settings

    def configure_with_conflict(*args, **kwargs):
        result = configure(*args, **kwargs)
        monitor = robot.state_value["motor_velocity_guard"]
        if conflict == "event":
            monitor["event"] = {"generation": monitor["generation"], "reason": "new fault"}
        else:
            monitor["generation"] += 1
        return result

    monkeypatch.setattr(robot, "configure_settings", configure_with_conflict)
    with pytest.raises(motion_guard.GuardFault):
        guard.arm(robot)
    assert not guard.active and len(robot.actions) == 1


def make_sampler(tmp_path, monkeypatch, robot, acquisition, limit=0.15, post_stop_s=None):
    robot.state_value["control_lease"]["active"] = False
    plan = {
        "schema_version": 1,
        "purpose": "camera_calibration",
        "workspace_min": [0.2, -0.1, 0.02],
        "workspace_max": [0.4, 0.1, 0.1],
        "speed_m_s": 0.001,
        "angular_speed_rad_s": 0.01,
        "start": robot.state()["tcp_pose"],
        "waypoints": [{"id": "one", "pose": robot.state()["tcp_pose"]}],
        "frames": {},
        "motor_velocity_limit_rad_s": limit,
    }
    if post_stop_s is not None:
        plan["post_stop_observation_s"] = post_stop_s
    sampler = acquisition.Sampler(robot, {}, None, plan, tmp_path / "run")
    monkeypatch.setattr(robot, "fork", lambda **_kw: robot, raising=False)
    monkeypatch.setattr(robot, "query_state", robot.state, raising=False)
    sampler.move = lambda *_a: robot.actions.append(("move",))
    sampler.capture = lambda *_a: robot.actions.append(("capture",))
    return sampler


def test_sampler_restores_before_releasing_and_keeps_renewal_active(
    tmp_path, monkeypatch, clock, acquisition
):
    robot = Robot()
    sampler = make_sampler(tmp_path, monkeypatch, robot, acquisition)
    threads = []

    class Thread:
        def __init__(self, **_kwargs):
            self.active = False
            threads.append(self)

        def start(self):
            self.active = True

        def join(self, **_kwargs):
            self.active = False

    monkeypatch.setattr(acquisition.threading, "Thread", Thread)
    original_finish = sampler.motor_guard.finish

    def finish(client):
        assert threads[0].active
        original_finish(client)
        assert threads[0].active

    monkeypatch.setattr(sampler.motor_guard, "finish", finish)
    sampler.run()
    assert [a[0] for a in robot.actions] == [
        "configure",
        "move",
        "capture",
        "stop",
        "configure",
        "release",
    ]
    assert sampler.report["status"] == "captured"
    assert not sampler.report["motor_velocity_guard"]["restore_required"]


@pytest.mark.parametrize("limit", [None, 0.15])
def test_capture_status_stays_nonterminal_until_release(
    tmp_path, monkeypatch, clock, acquisition, limit
):
    robot = Robot()
    sampler = make_sampler(tmp_path, monkeypatch, robot, acquisition, limit=limit)
    report_path = sampler.directory / "report.json"
    saved = []
    original_save = sampler.save

    def save():
        original_save()
        saved.append(json.loads(report_path.read_text()))

    monkeypatch.setattr(sampler, "save", save)
    if sampler.motor_guard is not None:
        sampler.motor_guard.save = save
    release = robot.release_control

    def release_control():
        assert json.loads(report_path.read_text())["status"] == "stopping"
        assert all(row["status"] != "captured" for row in saved)
        release()

    monkeypatch.setattr(robot, "release_control", release_control)
    sampler.run()
    assert saved[-1]["status"] == "captured"
    assert all(row["status"] != "captured" for row in saved[:-1])
    assert robot.actions[-1] == ("release",)


@pytest.mark.skipif("fork" not in multiprocessing.get_all_start_methods(), reason="requires fork")
@pytest.mark.parametrize("cutoff", ["stop", "observation", "release", "released"])
def test_process_exit_during_cleanup_never_leaves_captured_report(
    tmp_path, monkeypatch, clock, acquisition, cutoff
):
    robot = Robot()
    sampler = make_sampler(tmp_path, monkeypatch, robot, acquisition)
    original_stop = robot.stop
    original_finish = sampler.motor_guard.finish
    original_release = robot.release_control

    def stop():
        if cutoff == "stop":
            os._exit(73)
        original_stop()

    def finish(client):
        if cutoff == "observation":
            # Reproduce a guard snapshot saved before the full stop window.
            sampler.motor_guard.report["motor_velocity_guard"]["post_stop_observed_s"] = 3
            sampler.motor_guard.save()
            os._exit(73)
        original_finish(client)

    def release():
        if cutoff == "release":
            os._exit(73)
        original_release()
        if cutoff == "released":
            os._exit(73)

    monkeypatch.setattr(robot, "stop", stop)
    monkeypatch.setattr(sampler.motor_guard, "finish", finish)
    monkeypatch.setattr(robot, "release_control", release)
    child = multiprocessing.get_context("fork").Process(target=sampler.run)
    child.start()
    try:
        child.join(timeout=5)
        assert child.exitcode == 73
    finally:
        if child.is_alive():
            child.kill()
            child.join(timeout=5)
        child.close()
    stored = json.loads((sampler.directory / "report.json").read_text())
    assert stored["status"] == "stopping"
    assert "error" not in stored
    if cutoff == "observation":
        assert stored["motor_velocity_guard"]["post_stop_observed_s"] == 3
        assert stored["motor_velocity_guard"]["restore_required"]


@pytest.mark.parametrize("interrupt", ["cancel", "renewal"])
def test_cleanup_interruption_cannot_be_promoted_to_success(
    tmp_path, monkeypatch, clock, acquisition, interrupt
):
    robot = Robot()
    sampler = make_sampler(tmp_path, monkeypatch, robot, acquisition)
    original_finish = sampler.motor_guard.finish

    def finish(client):
        if interrupt == "cancel":
            sampler.cancel.set()
        else:
            sampler.failures.append("TimeoutError during lease renewal")
        original_finish(client)

    monkeypatch.setattr(sampler.motor_guard, "finish", finish)
    with pytest.raises(acquisition.AcquisitionFault, match="interrupted during cleanup"):
        sampler.run()
    stored = json.loads((sampler.directory / "report.json").read_text())
    assert stored["status"] == "stopped"
    assert stored["motor_velocity_guard"]["status"] == "restored"
    assert robot.actions[-1] == ("release",)


def test_sampler_refuses_motion_until_monitor_is_ready(tmp_path, monkeypatch, clock, acquisition):
    robot = Robot()
    robot.ready = False
    sampler = make_sampler(tmp_path, monkeypatch, robot, acquisition)
    with pytest.raises(acquisition.AcquisitionFault, match="fresh motor frames"):
        sampler.run()
    assert "move" not in [a[0] for a in robot.actions]
    assert robot.actions[-1] == ("release",)
    assert sampler.report["status"] == "stopped"


def test_sampler_preserves_motion_failure_after_latched_fault_cleanup(
    tmp_path, monkeypatch, clock, acquisition
):
    robot = Robot()
    sampler = make_sampler(tmp_path, monkeypatch, robot, acquisition)

    def move(*_args):
        robot.actions.append(("move",))
        event = {"reason": "velocity", "generation": sampler.motor_guard.generation}
        robot.state_value["motor_velocity_guard"]["event"] = event
        robot.state_value.update(
            mode="fault",
            errors=["Motor velocity guard: velocity"],
            motion={"id": "aborted-motion", "status": "aborted", "velocity_guard": event},
        )
        raise acquisition.AcquisitionFault("original motion aborted")

    sampler.move = move
    with pytest.raises(acquisition.AcquisitionFault, match="original motion aborted"):
        sampler.run()
    assert sampler.report["status"] == "stopped"
    assert sampler.report["error"] == "original motion aborted"
    assert sampler.report["motor_velocity_guard"]["status"] == "restored"
    assert "cleanup_error" not in sampler.report
    assert "capture" not in [a[0] for a in robot.actions]
    assert robot.actions[-1] == ("release",)
    assert robot.state_value["motion"]["status"] == "aborted"


@pytest.mark.parametrize("duration,event_at", [(5, 2), (20, 10)])
def test_event_after_last_capture_fails_run_even_when_cleanup_succeeds(
    tmp_path, monkeypatch, clock, acquisition, duration, event_at
):
    robot = Robot()
    sampler = make_sampler(tmp_path, monkeypatch, robot, acquisition, post_stop_s=duration)
    event = {"reason": "motor velocity exceeds configured limit", "generation": 8}

    def delayed_event():
        if clock[0] >= event_at and robot.values[motion_guard.SETTING] is not None:
            robot.state_value["motor_velocity_guard"]["event"] = event
            robot.state_value.update(
                mode="fault", errors=["Motor velocity guard: " + event["reason"]]
            )
        return robot.state()

    monkeypatch.setattr(robot, "query_state", delayed_event)
    with pytest.raises(acquisition.AcquisitionFault, match="after sampling"):
        sampler.run()
    assert ("capture",) in robot.actions
    assert robot.actions[-1] == ("release",)
    stored = json.loads((tmp_path / "run" / "report.json").read_text())
    assert stored["status"] == "stopped" and stored["post_stop_failure"] == event
    assert "cleanup_error" not in stored
    record = stored["motor_velocity_guard"]
    assert record["status"] == "restored" and not record["restore_required"]
    assert record["post_stop_observed_s"] >= duration
    assert record["before_restore"]["motor_velocity_guard"]["event"] == event
    assert robot.values == {motion_guard.SETTING: None, "unrelated": 42}


@pytest.mark.parametrize("duration", [True, 4.99, 30.01, float("nan"), float("inf"), "20"])
def test_invalid_post_stop_window_is_rejected_before_hardware(duration):
    with pytest.raises(ValueError, match="post-stop observation"):
        motion_guard.MotorVelocityGuard(
            0.15, "test", {}, lambda: None, post_stop_observation_s=duration
        )


def test_successful_capture_cannot_hide_failed_cleanup(tmp_path, monkeypatch, clock, acquisition):
    robot = Robot()
    sampler = make_sampler(tmp_path, monkeypatch, robot, acquisition)
    sampler.capture = lambda *_a: robot.values.update(unrelated=99)
    with pytest.raises(acquisition.AcquisitionFault, match="externally"):
        sampler.run()
    assert "release" not in [a[0] for a in robot.actions]
    assert sampler.report["status"] == "cleanup_failed"
    stored = json.loads((tmp_path / "run" / "report.json").read_text())
    assert stored["motor_velocity_guard"]["restore_required"]


def test_ros_cleanup_unavailable_preserves_recovery_requirement(
    tmp_path, monkeypatch, clock, acquisition
):
    robot = Robot()
    sampler = make_sampler(tmp_path, monkeypatch, robot, acquisition)

    def unavailable(**_kwargs):
        raise RuntimeError("ROS control unavailable")

    monkeypatch.setattr(robot, "fork", unavailable)
    with pytest.raises(acquisition.AcquisitionFault, match="ROS control unavailable"):
        sampler.run()
    assert sampler.report["status"] == "cleanup_failed"
    assert sampler.report["motor_velocity_guard"]["restore_required"]
    assert "release" not in [action[0] for action in robot.actions]


def test_legacy_plan_and_passive_observation_do_not_configure_monitor(
    tmp_path, monkeypatch, clock, acquisition
):
    robot = Robot()
    sampler = make_sampler(tmp_path, monkeypatch, robot, acquisition, limit=None)
    sampler.run()
    assert "configure" not in [a[0] for a in robot.actions]
    robot.actions.clear()
    sampler.motor_guard = motion_guard.MotorVelocityGuard(
        0.15, sampler.owner, sampler.report, sampler.save
    )
    sampler.capture = lambda *_a: sampler.report["samples"].append({"after": robot.state()})
    sampler.observe(1)
    assert robot.actions == []


@pytest.mark.parametrize("limit", [True, float("nan"), float("inf"), 0, -0.1, 0.151, "0.1"])
def test_invalid_velocity_limit_rejected_before_hardware(tmp_path, monkeypatch, limit, acquisition):
    with pytest.raises(ValueError, match="motor velocity limit"):
        make_sampler(tmp_path, monkeypatch, Robot(), acquisition, limit)


def test_stop_waits_for_native_ack_of_frozen_tracking_target(guarded, monkeypatch):
    robot, guard, report, _ = guarded
    guard.arm(robot)
    target = robot.state_value["target_positions"][:]
    robot.state_value["extra"]["motor_mapping"]["actuator_target"] = target
    old = target[:]
    old[-1] += 0.000004
    original_state = robot.state
    calls = []

    def state():
        value = original_state()
        calls.append(True)
        if len(calls) <= 2:
            value["extra"]["driver"]["mit_target"] = old
        return value

    monkeypatch.setattr(robot, "state", state)
    guard.finish(robot)
    record = report["motor_velocity_guard"]
    assert [s["acknowledged"] for s in record["stop_acknowledgement"]] == [False, False, True]
    assert record["status"] == "restored"
    assert len(robot.actions) == 2  # Arm and clear only; no command retry.


@pytest.mark.parametrize("field", ["mit_target_velocity", "mit_target_torque"])
def test_stop_waits_for_native_zero_command_acknowledgement(guarded, monkeypatch, field):
    robot, guard, report, _ = guarded
    guard.arm(robot)
    original_state = robot.state
    reads = []

    def state():
        value = original_state()
        reads.append(True)
        if len(reads) <= 2:
            value["extra"]["driver"][field][0] = 0.0001
        return value

    monkeypatch.setattr(robot, "state", state)
    guard.finish(robot)
    record = report["motor_velocity_guard"]
    assert [s["acknowledged"] for s in record["stop_acknowledgement"]] == [False, False, True]
    assert record["status"] == "restored"
    assert len(robot.actions) == 2


@pytest.mark.parametrize("failure", ["missing_ack", "changed_declaration"])
def test_stop_ack_wait_retains_monitor_on_timeout_or_changed_command(guarded, monkeypatch, failure):
    robot, guard, report, _ = guarded
    guard.arm(robot)
    target = robot.state_value["target_positions"][:]
    target[-1] += 0.000004
    robot.state_value["extra"]["motor_mapping"]["actuator_target"] = target
    original_state = robot.state
    calls = []

    def state():
        value = original_state()
        calls.append(True)
        if failure == "changed_declaration" and len(calls) > 1:
            value["extra"]["motor_mapping"]["actuator_target"][-1] += 0.000004
        return value

    monkeypatch.setattr(robot, "state", state)
    with pytest.raises(motion_guard.GuardFault, match="changed|timed out"):
        guard.finish(robot)
    assert report["motor_velocity_guard"]["restore_required"]
    assert len(robot.actions) == 1


def test_stop_reconciliation_uses_current_server_state_when_publication_lags(guarded, monkeypatch):
    robot, guard, report, _ = guarded
    guard.arm(robot)
    current = robot.state
    stale = robot.state()
    stale.update(mode="movel", motion={"id": "previous", "status": "running"})
    reads = []

    def query_state():
        reads.append(True)
        return current()

    monkeypatch.setattr(robot, "query_state", query_state, raising=False)
    monkeypatch.setattr(robot, "state", lambda: copy.deepcopy(stale))
    guard.finish(robot)
    assert len(reads) > 5
    assert report["motor_velocity_guard"]["stop_state_source"] == "transactional read"
    assert report["motor_velocity_guard"]["status"] == "restored"
    assert len(robot.actions) == 2
