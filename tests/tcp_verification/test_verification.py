"""Plan binding and independent stop / review gates; no device access."""

import copy
import threading
from types import SimpleNamespace

import pytest
from robot_calibration_ros.tcp_verification.adapters.m1.scara_board import route
from robot_calibration_ros.tcp_verification.geometry import cartesian_route
from robot_calibration_ros.tcp_verification.node import Rehearsal
from robot_calibration_ros.tcp_verification.recipe import (
    DEFAULTS,
    rate_profile,
    recipe,
)
from robot_calibration_ros.tcp_verification.session import Console, Job, measurements


def test_requests_survive_route_reconstruction_and_are_not_hardware_permissions():
    speeds = dict(traverse=64, approach=22, lift=39, **{"return": 70})
    accelerations = dict(traverse=100, approach=77, lift=1, **{"return": 100})
    config = recipe(
        dict(DEFAULTS, point_distance_mm=-0.5, speeds=speeds, accelerations=accelerations)
    )
    demo = Rehearsal()
    plan = demo.preview(config, None).plan
    assert [s["speed"] for s in plan["steps"][:3]] == [64, 22, 39]
    assert plan["steps"][-1]["speed"] == 70
    assert [s["acceleration"] for s in plan["steps"][:3]] == [100, 77, 1]
    assert plan["steps"][-1]["acceleration"] == 100
    assert plan["steps"] == cartesian_route(plan["board"], plan["start_tcp_m"], plan["orientation"])


@pytest.mark.parametrize("bad", [True, 100.0, 0, 101, "25", None])
def test_reject_invalid_speed_before_preview(bad):
    with pytest.raises(ValueError):
        recipe(dict(DEFAULTS, speeds=dict(DEFAULTS["speeds"], approach=bad)))


@pytest.mark.parametrize("distance", [2.0, 20.0, 0.0, -0.5, -2.0])
def test_signed_distance_changes_only_target_z_and_preserves_feature_geometry(distance):
    demo = Rehearsal()
    base = demo.preview(recipe(DEFAULTS), None).plan
    preview = demo.preview(recipe(dict(DEFAULTS, point_distance_mm=distance)), None)
    plan = preview.plan
    assert plan["board"]["reference"] == base["board"]["reference"]
    assert plan["board"]["targets"] == base["board"]["targets"]
    for step, original in zip(plan["steps"], base["steps"], strict=True):
        if step["phase"] == "position":
            expected = original["tcp_m"].copy()
            expected[2] += distance / 1000
            assert step["tcp_m"] == pytest.approx(expected)
            assert step["orientation"] == plan["orientation"]
        else:
            assert step == original
    public = preview.public()
    assert public["point_distance_mm"] == distance
    assert len(public["points"]) == 20
    for point in public["points"]:
        assert point["target_xyz"] == pytest.approx([*point["xyz"][:2], point["xyz"][2] + distance])


@pytest.mark.parametrize("bad", [True, None, "2", float("nan"), float("inf"), -float("inf")])
def test_distance_requires_a_finite_signed_number(bad):
    with pytest.raises(ValueError, match="距离"):
        recipe(dict(DEFAULTS, point_distance_mm=bad))


@pytest.mark.parametrize("distance", [30, -1000])
def test_offset_route_still_requires_clearance_and_reachable_endpoints(distance):
    with pytest.raises(ValueError):
        plan = Rehearsal().preview(recipe(DEFAULTS), None).plan
        plan["board"]["point_distance_mm"] = distance
        route(plan["board"], [0.1, 0.9, 0.14, 0.2], [0, 0, -0.03], position_only=True)


def test_old_mode_or_probe_settings_cannot_select_a_different_executor():
    for old in (
        dict(DEFAULTS, position_only=False),
        dict(DEFAULTS, speeds=dict(DEFAULTS["speeds"], probe=100)),
    ):
        with pytest.raises(ValueError):
            recipe(old)


def test_csv_keeps_feature_height_separate_from_offset_target(tmp_path, monkeypatch):
    import csv

    import numpy as np
    from robot_calibration_ros.tcp_verification.acquisition import plan_files as write

    preview = Rehearsal().preview(recipe(dict(DEFAULTS, point_distance_mm=-0.5)), None)
    plan = preview.plan
    plan["board"]["reference_sequence"] = 1
    for target in plan["board"]["targets"]:
        target["observations"] = [dict(sequence=1, pixel=[20 + target["index"], 20])]
    write(tmp_path, plan, [SimpleNamespace(sequence=1, image=np.zeros((80, 80, 3), np.uint8))])
    with (tmp_path / "corners.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 20
    for row in rows:
        assert float(row["point_distance_mm"]) == -0.5
        assert float(row["target_z_mm"]) - float(row["z_mm"]) == pytest.approx(-0.5)


def test_profile_distinguishes_ordinary_path_from_joint_and_extended_rates():
    info = dict(point_limits=dict(max_speed=100, max_linear_speed=20))
    ordinary = rate_profile(info)
    assert ordinary["advertised"] is False
    assert ordinary["limits"] == {}
    info["linear_path_limits"] = {"max_speed_l": 100}
    assert set(rate_profile(info)["limits"].values()) == {100}
    info["speed_policy"] = dict(max_speed_percent=10, unqualified_path_max=3)
    assert set(rate_profile(info)["limits"].values()) == {3}
    for value in (None, True, 0, 101):
        info["linear_path_limits"] = {"max_speed_l": value}
        with pytest.raises(ValueError):
            rate_profile(info)


@pytest.mark.parametrize("speed", [1, 5, 30, 100])
def test_exact_visit_speed_reaches_controller_preflight_without_implicit_acceleration(speed):
    from robot_calibration_ros.tcp_verification.adapters.m1.scara_probe import preview_visit_path

    steps = [
        dict(positions=[0.0, 0.5, 0.1, 0.0], speed=speed),
        dict(positions=[0.0, 0.5, 0.12, 0.0], speed=3),
    ]
    calls = []

    def reject(lines):
        calls.append(lines)
        raise RuntimeError("controller declined")

    with pytest.raises(RuntimeError, match="controller declined"):
        preview_visit_path(SimpleNamespace(preview_lines=reject), {}, steps)
    assert calls == [steps]


@pytest.mark.parametrize("speed", [1, 5, 15, 30, 50, 100])
@pytest.mark.parametrize("explicit", [False, True])
def test_full_speed_ordinary_path_preserves_each_phase_and_return(speed, explicit):
    from dobot_control import line_path, point
    from robot_calibration_ros.tcp_verification.adapters.m1.scara_probe import preview_visit_path

    state = dict(
        instance_id="fixture",
        command_generation=7,
        settings_revision=1,
        frames=dict(revision=0),
        positions=[0.1, 0.6, 0.12, 0.2],
    )
    steps = [
        dict(positions=[0.1, 0.6, 0.1, 0.2], speed=speed),
        dict(positions=state["positions"], speed=speed),
    ]
    accelerations = (1, 100) if explicit else (3, 5)
    if explicit:
        for step, acc in zip(steps, accelerations, strict=True):
            step["acceleration"] = acc
    ratios = [dict(speed_l=speed, acc_l=a, cp=0) for a in accelerations]
    reply = dict(
        plan_id="fixture",
        identity=list(point.identity(state)),
        start=state["positions"],
        lines=steps,
        planned_ratios=ratios,
        interpolation="MovL",
        motion_authorized=False,
    )
    client = SimpleNamespace(preview_lines=lambda lines: copy.deepcopy(reply))
    assert (
        preview_visit_path(client, state, steps, line_path.limits(acceleration=explicit))[
            "planned_ratios"
        ]
        == ratios
    )
    reply["planned_ratios"][-1]["acc_l"] = 99
    with pytest.raises(RuntimeError, match="倍率"):
        preview_visit_path(client, state, steps, line_path.limits(acceleration=explicit))


@pytest.mark.parametrize("changed", ["speed", "position", "identity", "unauthorized", "ratios"])
def test_visit_requires_exact_response(changed):
    from dobot_control import point
    from robot_calibration_ros.tcp_verification.adapters.m1.scara_probe import preview_visit_path

    state = dict(
        instance_id="controller",
        command_generation=7,
        settings_revision=1,
        frames={"revision": 0},
        positions=[0.1, 0.6, 0.12, 0.2],
    )
    steps = [
        dict(positions=[0.1, 0.6, 0.1, 0.2], speed=3),
        dict(positions=state["positions"], speed=4),
    ]

    def preview(lines):
        response = dict(
            identity=list(point.identity(state)),
            interpolation="MovL",
            plan_id="id",
            lines=lines,
            start=state["positions"],
            motion_authorized=False,
        )
        if changed == "speed":
            lines[0]["speed"] = 1
        if changed == "position":
            lines[-1]["positions"] = [0.1, 0.6, 0.11, 0.2]
        if changed == "identity":
            response["identity"][0] = "replacement"
        if changed == "unauthorized":
            response["motion_authorized"] = True
        if changed == "ratios":
            response["planned_ratios"] = [{"speed_l": 3}, {"speed_l": 2}]
        return response

    with pytest.raises(RuntimeError):
        preview_visit_path(SimpleNamespace(preview_lines=preview), state, steps)


def test_rate_inspection_never_creates_an_execution_or_changes_review():
    calls = []
    backend = SimpleNamespace(
        mode="hardware", active=lambda: None, inspect_rates=lambda key: calls.append(key)
    )
    console = Console(backend, "fixture")
    before = console.state()
    console.post("/api/verify/rates", dict(robot="arm_dobot"))
    assert console.state() == before and console.thread is None
    with pytest.raises(ValueError):
        console.post("/api/verify/rates", dict(robot="/unknown"))
    assert calls == ["arm_dobot"]


def test_review_cannot_be_reused_changed_or_transferred():
    app = Console(Rehearsal(), "fixture")
    try:
        app.post("/api/verify/preview", {"config": DEFAULTS})
        app.thread.join(3)
        assert app.state()["status"] == "ready"
        action = "/api/verify/execute"
        request = dict(config=DEFAULTS, confirmed=True, sha=app.state()["sha"])
        edited = copy.deepcopy(request)
        edited["config"]["speeds"]["lift"] += 1
        acceleration_edit = copy.deepcopy(request)
        acceleration_edit["config"]["accelerations"]["return"] = 100
        distance_edit = copy.deepcopy(request)
        distance_edit["config"]["point_distance_mm"] = -0.5
        for payload in (
            edited,
            acceleration_edit,
            distance_edit,
            dict(request, sha="old"),
            dict(request, confirmed=1),
        ):
            with pytest.raises(ValueError):
                app.post(action, payload)
        receipt = app.post(action, request)
        assert receipt["token"] not in str(app.state())
        with pytest.raises(ValueError):
            app.post("/api/verify/heartbeat", {"token": "other tab"})
        app.stop()
        app.thread.join(3)
        assert app.state()["status"] == "interrupted"
        with pytest.raises(ValueError):
            app.post(action, request)
    finally:
        app.close()


def test_expired_heartbeat_latches_abort_even_if_client_returns():
    job = Job("reviewed")
    run = SimpleNamespace(abort=threading.Event())
    job.attach(run)
    job.deadline = 0
    with pytest.raises(RuntimeError, match="心跳"):
        job.check()
    assert run.abort.is_set()
    job.deadline = float("inf")
    with pytest.raises(RuntimeError):
        job.check()


def test_report_uses_measured_endpoint_and_uncompressed_probe_offset():
    row = dict(index=7, nominal_m=[0.1, 0.2, 0.03])
    assert measurements(
        [
            dict(row, measured_tcp_m=[0.1002, 0.1999, 0.03]),
            dict(row, uncompressed_tcp_m=[0.1, 0.2, 0.0297]),
        ]
    ) == [dict(index=7, delta=[0.2, -0.1, 0]), dict(index=7, delta=[0, 0, -0.3])]


def test_monitor_uses_only_a_newer_bound_read_before_the_watchdog(monkeypatch):
    from contextlib import nullcontext

    from robot_calibration_ros.tcp_verification.adapters.m1 import feedback

    clock = SimpleNamespace(time=lambda: 100.0, monotonic=lambda: 10.0)
    monkeypatch.setattr(feedback, "time", clock)
    sample = dict(
        backend="hardware",
        feedback_backend="cpp",
        connected=True,
        enabled=True,
        instance_id="origin",
        timestamp=99.96,
        driver_monotonic=9.87,
        timestamp_ms=101,
        feedback_age=0.13,
        feedback_packet_age=0.08,
        feedback_frozen=False,
        feedback_generation=1,
        takeover_generation=2,
        settings_revision=3,
        frames={},
        joint_names=["J1"],
        errors=[],
        feedback_clock=dict(freeze_faults=0),
        mode="running",
        ros2_control=dict(armed=True, stopping=False),
    )
    expected = feedback.identity(sample)
    fresh = dict(
        sample,
        timestamp=99.998,
        timestamp_ms=140,
        driver_monotonic=9.99,
        feedback_age=0.01,
        feedback_packet_age=0.01,
    )
    reads = []

    def query():
        reads.append(True)
        return fresh

    observer = SimpleNamespace(query_state=query)
    client = SimpleNamespace(
        server_instance="station", state=lambda: sample, scoped=lambda: nullcontext(observer)
    )
    monitor = feedback.FeedbackMonitor()
    assert monitor.read(client, expected, 0, True)["timestamp_ms"] == 140
    assert observer.timeout <= 0.02 and observer.server_instance == "station"
    sample["feedback_age"] = 0.201
    clock.monotonic = lambda: 10.071
    clock.time = lambda: 100.071
    assert monitor.read(client, expected, 0, True)["feedback_age"] == pytest.approx(0.083)
    assert len(reads) == 1
    with pytest.raises(RuntimeError, match="Stale measurement"):
        feedback.FeedbackMonitor().read(client, expected, 0, True)
    sample["errors"] = ["fault"]
    assert monitor.read(client, expected, 0, True)["errors"] == ["fault"]
    assert len(reads) == 1
    sample.update(errors=[], feedback_age=0.12)
    assert monitor.read(client, expected, 0, False) is sample
    fresh["takeover_generation"] += 1
    with pytest.raises(RuntimeError, match="代次"):
        monitor.read(client, expected, 0, True)
    fresh.update(takeover_generation=2, feedback_clock=dict(freeze_faults=1))
    with pytest.raises(RuntimeError, match="Stale"):
        monitor.read(client, expected, 0, True)


def test_recovery_requires_explicit_review_and_does_not_start_motion():
    calls = []
    backend = SimpleNamespace(
        mode="hardware",
        active=lambda: None,
        acknowledge=lambda data, sha, job: calls.append((sha, job.confirmed)),
    )
    console = Console(backend, "fixture")
    request = dict(config=DEFAULTS, interruption="a" * 64)
    with pytest.raises(ValueError):
        console.post("/api/verify/acknowledge", request)
    console.post("/api/verify/acknowledge", dict(request, confirmed=True))
    console.thread.join(2)
    assert calls == [("a" * 64, True)]
    assert console.state()["status"] == "reviewed_stop"
    with pytest.raises(ValueError):
        console.post("/api/verify/execute", dict(request, confirmed=True))
    console.close()


def idle_sample(**changes):
    import time

    return dict(
        dict(
            backend="hardware",
            connected=True,
            enabled=True,
            command_ready=False,
            read_only=False,
            errors=[],
            mode="idle",
            device_mode="idle",
            robot_type=4,
            user=0,
            tool=0,
            payload_kg=0,
            speed_scaling=100,
            joint_speed_ratio=50,
            joint_acceleration_ratio=50,
            ros2_control=dict(armed=False, claimed=False, stopping=False),
            control_framework="ros2_control",
            joint_names=["joint1", "joint2", "joint3", "joint4"],
            velocities=[0.0] * 4,
            positions=[0.1, 0.6, 0.1, 0.2],
            flange_pose={"position": [0.3, 0.1, 0.1]},
            frames={"tcp": {"active": "flange"}, "revision": 0},
            instance_id="A",
            command_generation=7,
            feedback_generation=2,
            takeover_generation=1,
            settings_revision=3,
            timestamp=time.time(),
            timestamp_ms=1000,
            feedback_backend="cpp",
            feedback_age=0.01,
            feedback_packet_age=0.005,
            feedback_frozen=False,
            feedback_clock=dict(freeze_ms=0, freeze_faults=0),
        ),
        **changes,
    )


def repeated_sample(**changes):
    fields = dict(
        feedback_frozen=True,
        feedback_age=0.22,
        feedback_clock=dict(freeze_ms=210.0, freeze_faults=0),
    )
    return idle_sample(**dict(fields, **changes))


@pytest.mark.parametrize("ready", [False, True], ids=["externally-powered", "already-ready"])
def test_preflight_observes_either_shared_drive_state_without_enable(ready):
    from robot_calibration_ros.tcp_verification.adapters.m1.feedback import PreflightFeedback

    graph = dict(armed=ready, claimed=ready, stopping=False)
    replies = iter(
        [
            repeated_sample(ros2_control=graph, command_ready=ready),
            idle_sample(ros2_control=graph, command_ready=ready, timestamp_ms=1224),
        ]
    )
    # A read-only client is sufficient, even when another client has armed the driver.
    result = PreflightFeedback(SimpleNamespace(query_state=lambda: next(replies)), Job()).idle()
    assert result["command_generation"] == 7
    assert result["ros2_control"]["armed"] is ready


@pytest.mark.parametrize(
    "fault",
    [
        dict(enabled=False),
        dict(command_ready=False),
        dict(motion=True),
        dict(drag=True),
        dict(errors=["alarm"]),
        dict(ros2_control=dict(armed=True, claimed=True, stopping=True)),
    ],
)
def test_shared_readiness_does_not_allow_busy_or_faulted_preflight(fault):
    from robot_calibration_ros.tcp_verification.adapters.m1.feedback import PreflightFeedback

    fields = dict(command_ready=True, ros2_control=dict(armed=True, claimed=True, stopping=False))
    sample = idle_sample(**dict(fields, **fault))
    with pytest.raises(RuntimeError):
        PreflightFeedback(SimpleNamespace(query_state=lambda: sample), Job()).idle()


def test_shared_preflight_does_not_weaken_stop_release_check():
    from robot_calibration_ros.point_capture import require_idle

    sample = idle_sample(
        command_ready=True, ros2_control=dict(armed=True, claimed=True, stopping=False)
    )
    require_idle(sample, released=None)
    require_idle(sample, released=False)
    with pytest.raises(RuntimeError):
        require_idle(sample, released=True)


@pytest.mark.parametrize("ready", [False, True], ids=["attach-once", "reuse-other-client"])
def test_run_begin_uses_shared_ready_state_and_tracks_actual_generation(tmp_path, ready):
    from robot_calibration_ros.point_capture import identity
    from robot_calibration_ros.tcp_verification.adapters.m1.scara_probe import Run

    initial = idle_sample(
        command_ready=ready, ros2_control=dict(armed=ready, claimed=ready, stopping=False)
    )
    current = copy.deepcopy(initial)
    enables = []

    def enable():
        enables.append(True)
        current.update(
            command_ready=True,
            command_generation=current["command_generation"] + 1,
            ros2_control=dict(armed=True, claimed=True, stopping=False),
        )
        return copy.deepcopy(current)

    client = SimpleNamespace(
        query_state=lambda: copy.deepcopy(current),
        state=lambda: copy.deepcopy(current),
        enable=enable,
    )
    plan = dict(
        tool=dict(definition=dict(position=[0.0, 0.0, -0.11])),
        position_only=True,
        steps=[],
        generation=initial["command_generation"],
        start=initial["positions"],
        controller_identity=identity(initial),
        board=dict(targets=[]),
        mode="loopback",
    )
    run = Run(plan, client, None, None, None, None, None, tmp_path, lambda: True)
    run.begin()
    assert enables == ([] if ready else [True])
    assert run.generation == current["command_generation"] == (7 if ready else 8)
    assert run.state()["command_ready"]
    # Another client's subsequent command invalidates the prepared run.
    current["command_generation"] += 1
    with pytest.raises(RuntimeError, match="Changed controller"):
        run.state()


def test_duplicate_preflight_waits_for_new_device_time_and_restarts_stationary_window():
    from robot_calibration_ros.tcp_verification.adapters.m1.feedback import PreflightFeedback

    samples = iter([idle_sample(), repeated_sample(), idle_sample(timestamp_ms=1224)])
    reader = PreflightFeedback(SimpleNamespace(state=lambda: next(samples)), Job())
    reader.read()
    old = reader.reader.window
    result = reader.read()
    assert result["timestamp_ms"] == 1224 and reader.reader.window is not old
    assert result.stationary_error
    queries = iter([repeated_sample(), idle_sample(timestamp_ms=1224)])
    reader = PreflightFeedback(SimpleNamespace(query_state=lambda: next(queries)), Job())
    assert reader.idle()["timestamp_ms"] == 1224


@pytest.mark.parametrize(
    "fault",
    [
        {"command_generation": 8},
        {"feedback_generation": 3},
        {"takeover_generation": 2},
        {"stop_unconfirmed": True},
        {"drag": True},
        {"errors": ["alarm"]},
        {"feedback_clock": dict(freeze_ms=0, freeze_faults=1)},
        {"timestamp_ms": 1000},
        {"timestamp_ms": 999},
        {"ros2_control": dict(armed=True, claimed=True, stopping=False)},
    ],
)
def test_repeat_does_not_conceal_fault_or_takeover(fault):
    from robot_calibration_ros.tcp_verification.adapters.m1.feedback import PreflightFeedback

    replies = iter([repeated_sample(), idle_sample(**dict({"timestamp_ms": 1224}, **fault))])
    with pytest.raises(RuntimeError):
        PreflightFeedback(SimpleNamespace(query_state=lambda: next(replies)), Job()).idle()


def test_preflight_repeat_cannot_extend_deadline_or_mask_packet_loss(monkeypatch):
    from robot_calibration_ros.tcp_verification.adapters.m1 import feedback

    t = [0.0]
    job = Job()
    monkeypatch.setattr(job.cancelled, "wait", lambda interval: t.__setitem__(0, t[0] + interval))
    wall = repeated_sample()
    monkeypatch.setattr(
        feedback, "time", SimpleNamespace(monotonic=lambda: t[0], time=lambda: wall["timestamp"])
    )
    with pytest.raises(RuntimeError, match="时限|超时"):
        feedback.PreflightFeedback(SimpleNamespace(query_state=lambda: wall), job).idle()
    assert t[0] <= 0.281
    with pytest.raises(RuntimeError, match="packet delivery"):
        feedback.PreflightFeedback(
            SimpleNamespace(query_state=lambda: dict(wall, feedback_packet_age=0.121)), job
        ).idle()


@pytest.mark.parametrize("bad", [True, 100.0, 0, 101, "25", None])
def test_reject_invalid_acceleration_before_preview(bad):
    with pytest.raises(ValueError, match="加速度"):
        recipe(dict(DEFAULTS, accelerations=dict(DEFAULTS["accelerations"], approach=bad)))


def test_legacy_recipe_receives_conservative_acceleration_defaults():
    old = {k: v for k, v in DEFAULTS.items() if k != "accelerations"}
    assert recipe(old)["accelerations"] == DEFAULTS["accelerations"]
    from robot_calibration_ros.tcp_verification.adapters.m1.scara_probe import preview_visit_path

    with pytest.raises(ValueError, match="未声明"):
        preview_visit_path(
            None, {}, [dict(positions=[0, 0.5, 0.1, 0], speed=10, acceleration=30)], {}
        )


def test_acceleration_capability_requires_an_explicit_boolean_and_valid_range():
    path = dict(max_speed_l=100, max_acc_l=100)
    assert rate_profile(dict(linear_path_limits=path))["acceleration_limits"] == {}
    for selectable in (False, True):
        caps = rate_profile(dict(linear_path_limits=dict(path, acc_l_selectable=selectable)))
        expected = (
            dict(traverse=100, approach=100, lift=100, **{"return": 100}) if selectable else {}
        )
        assert caps["acceleration_limits"] == expected
    for malformed in (1, "true", None):
        with pytest.raises(ValueError, match="布尔"):
            rate_profile(dict(linear_path_limits=dict(path, acc_l_selectable=malformed)))
    for bad in (True, 100.0, 0, 101, None):
        with pytest.raises(ValueError, match="倍率"):
            rate_profile(dict(linear_path_limits=dict(path, acc_l_selectable=True, max_acc_l=bad)))


@pytest.mark.parametrize("bad", [True, 1.0, None, 0, 101])
def test_preview_rejects_malformed_acceleration_even_when_equal_to_one(bad):
    from dobot_control import line_path, point
    from robot_calibration_ros.tcp_verification.adapters.m1.scara_probe import preview_visit_path

    state = dict(
        instance_id="fixture",
        command_generation=1,
        settings_revision=0,
        frames=dict(revision=0),
        positions=[0.1, 0.6, 0.12, 0.2],
    )
    steps = [
        dict(positions=[0.1, 0.6, 0.1, 0.2], speed=100, acceleration=1),
        dict(positions=state["positions"], speed=100, acceleration=1),
    ]
    reply = dict(
        plan_id="fixture",
        identity=list(point.identity(state)),
        start=state["positions"],
        lines=steps,
        interpolation="MovL",
        motion_authorized=False,
        planned_ratios=[dict(speed_l=100, acc_l=bad, cp=0), dict(speed_l=100, acc_l=1, cp=0)],
    )
    client = SimpleNamespace(preview_lines=lambda lines: copy.deepcopy(reply))
    with pytest.raises(RuntimeError, match="倍率"):
        preview_visit_path(client, state, steps, line_path.limits(acceleration=True))


def test_acceleration_display_clears_unmatched_and_missing_measurements(monkeypatch):
    from robot_calibration_ros.tcp_verification.adapters.m1.backend import (
        VerificationRun as run_type,
    )
    from robot_calibration_ros.tcp_verification.adapters.m1.scara_probe import Run

    monkeypatch.setattr(Run, "event", lambda *args, **kwargs: None)
    run = object.__new__(run_type)
    native = dict(source="30004", samples=3, override_seen=True, speed_l=37, acc_l=100)
    for kind in ("waypoint", "terminal"):

        def emit(value):
            motion = dict(measured_speeds=value)
            data = dict(sample=motion) if kind == "waypoint" else dict(result=dict(motion=motion))
            run.event(kind, **data)

        emit(native)
        assert (run.speed_l, run.acc_l) == (37, 100)
        for changes in (
            dict(samples=0),
            dict(samples=True),
            dict(source="requested"),
            dict(override_seen=False),
        ):
            emit(dict(native, **changes))
            assert run.speed_l is run.acc_l is None
        for bad in (None, True, 100.0, 0, 101):
            emit(dict(native, acc_l=bad))
            assert run.speed_l == 37 and run.acc_l is None
        emit(None)
        assert run.speed_l is run.acc_l is None
