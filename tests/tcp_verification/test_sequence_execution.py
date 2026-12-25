"""Evidence and review boundaries, using explicitly synthetic observations."""

import copy
import json
import time
from types import SimpleNamespace

import pytest
from robot_application_toolkit.sequence_evidence import SequenceEvidence
from robot_calibration_ros.tcp_verification.ros_sequence import compile_sequence
from robot_calibration_ros.tcp_verification.sequence_backend import review
from robot_calibration_ros.tcp_verification.sequence_run import SequenceRun
from robot_calibration_ros.tcp_verification.sequence_state import healthy, identity
from robot_runtime_common.tcp_catalog import digest
from test_ros_sequence import scene


def test_unhealthy_state_explains_actual_fault_and_age_without_guessing_other_modes():
    with pytest.raises(RuntimeError) as error:
        healthy(
            dict(
                backend="hardware",
                connected=True,
                timestamp=time.time() - 2,
                errors=["drive alarm 42"],
                mode="idle",
            )
        )
    assert "drive alarm 42" in str(error.value)
    assert "ROS 状态年龄" in str(error.value)
    assert "拖动" not in str(error.value)


def run_fixture(tmp_path):
    mount, tool, tcp, steps, profile = scene()
    # The original fixture has feature id 42, deliberately not the visit number.
    plan = dict(
        tool=dict(definition=tool),
        steps=steps,
        sequence_profile=dict(profile, rate_basis={}),
        board=dict(reference=dict(xyz=[[0, 0, 0]] * 43), point_distance_mm=-1.0),
    )
    compiled = compile_sequence(profile, ["j"], [0.0], mount, tool, steps)
    run = SequenceRun(plan, compiled, None, None, {}, None, tmp_path, lambda: True)
    run.receipt = SimpleNamespace(id="a" * 32)
    sequence = compiled.request
    store = SequenceEvidence()
    store.begin(
        run.receipt.id,
        joint_names=sequence.joint_names,
        base_frame=sequence.base_frame,
        link=sequence.link,
        target_offset=sequence.target_offset,
    )
    for i, item in enumerate(sequence.segments):
        store.append(
            run.receipt.id,
            dict(
                segment=i,
                positions=[0.1],
                timestamp_ms=1000 + 100 * i,
                constrained_pose=dict(
                    position=list(item.position), orientation=list(item.orientation)
                ),
                endpoint_observed=True,
                distance_m=0.0,
                measured_speeds=None,
                source="synthetic_test",
            ),
        )
    return run, store.get(run.receipt.id)


def test_feature_needs_observed_lift_and_duplicate_return_shares_last_measurement(tmp_path):
    run, evidence = run_fixture(tmp_path)
    first = copy.deepcopy(evidence)
    first["completed"] = first["completed"][:1]
    run.consume(first)
    assert not run.rows and run.pending["index"] == 42
    assert not run.retired.is_set() and not run.report["motion_completed"]
    run.consume(evidence)
    assert run.cursor == 2 and run.phase == "return"
    assert len(run.rows) == 1 and run.rows[0]["lift_timestamp_ms"] == 1100
    assert run.rate_feedback == []
    assert not run.report["position_verified"]  # observations alone are not success
    assert run.retired.is_set() and run.report["motion_completed"]


def test_missing_final_endpoint_keeps_motion_monitor_active(tmp_path):
    run, evidence = run_fixture(tmp_path)
    evidence["completed"][-1]["endpoint_observed"] = False
    with pytest.raises(RuntimeError, match="实测到位证据"):
        run.consume(evidence)
    assert not run.retired.is_set() and not run.report["motion_completed"]


@pytest.mark.parametrize("failure", [None, "action", "hold", "binding"])
def test_all_endpoints_end_motion_monitor_but_still_require_terminal_hold_and_binding(
    tmp_path, monkeypatch, failure
):
    from robot_calibration_ros.tcp_verification import sequence_run as module

    run, evidence = run_fixture(tmp_path)
    mount, _, tcp, _, _ = scene()
    final = dict(
        backend="hardware",
        connected=True,
        timestamp=time.time(),
        enabled=True,
        mode="idle",
        instance_id="synthetic",
        positions=[0.1],
        command_generation=12,
        joint_names=["j"],
        tcp_pose=mount,
        frames=dict(
            tool=dict(position=[0, 0, 0], orientation=[0, 0, 0, 1]), tcp=dict(mount_frame="mount")
        ),
        ros2_control=dict(armed=False, claimed=False, stopping=False),
    )
    run.plan.update(controller_identity=identity(final), start_tcp_m=tcp["position"])
    evidence.update(
        status="succeeded", stop_confirmed=failure != "hold", completed_count=2, final_generation=12
    )
    receipt = run.receipt
    receipt.feedback = True
    receipt.cancel = lambda: None
    calls = []

    def wait(_):
        calls.append(1)
        if len(calls) == 1:
            raise TimeoutError()
        assert run.retired.is_set() and run.report["motion_completed"]
        if failure == "binding":
            run.bound = lambda: False
        return SimpleNamespace(
            status=6 if failure == "action" else 4,
            result=SimpleNamespace(
                response=SimpleNamespace(
                    error_code=SimpleNamespace(val=-7 if failure == "action" else 1)
                )
            ),
        )

    receipt.wait = wait
    receipt.failure_reason = lambda _: "动作被取消或中断（PREEMPTED, code=-7）"
    run.action = SimpleNamespace(execute=lambda _: receipt)
    # During hold, no ordinary motion-phase state is available. Calling state
    # here would fail; final query_state remains fresh and independently required.
    run.client = SimpleNamespace(motion=lambda *args, **kwargs: evidence, query_state=lambda: final)
    original_watch = run.watch

    def watch_hold():
        assert run.retired.wait(2)
        original_watch()

    monkeypatch.setattr(run, "watch", watch_hold)
    run.cameras = {"top": object()}
    monkeypatch.setattr(module.field, "sample", lambda *args: [SimpleNamespace(image=None)])
    monkeypatch.setattr(
        module.field,
        "sample_after",
        lambda *args, **kwargs: [
            SimpleNamespace(
                image=None,
                sequence=i,
                connection_id=1,
                received_at_unix=time.time(),
                received_monotonic=time.monotonic(),
            )
            for i in range(5)
        ],
    )
    monkeypatch.setattr(module.field, "save_image", lambda *args: None)
    run.board = SimpleNamespace(freeze=lambda _: {}, check_reviewed=lambda *args: None)
    if failure:
        with pytest.raises(RuntimeError):
            run.run()
        assert run.report["status"] == "failed" and not run.report["position_verified"]
    else:
        assert run.run()["status"] == "completed"
        assert run.report["position_verified"] and run.report["stop_confirmed"]
    assert run.fault is None


@pytest.mark.parametrize("failure", ["uuid", "frame", "tool", "missing", "old", "far", "unordered"])
def test_mismatched_or_missing_actual_evidence_never_completes_a_point(tmp_path, failure):
    run, evidence = run_fixture(tmp_path)
    if failure == "uuid":
        evidence["id"] = "b" * 32
    elif failure == "frame":
        evidence["base_frame"] = "other"
    elif failure == "tool":
        evidence["target_offset"][0] += 0.01
    elif failure == "missing":
        evidence["completed"][0]["endpoint_observed"] = False
    elif failure == "old":
        evidence["completed"][1]["timestamp_ms"] = 900
    elif failure == "far":
        evidence["completed"][0]["constrained_pose"]["position"][0] += 0.004
    elif failure == "unordered":
        evidence["completed"].reverse()
    with pytest.raises(RuntimeError):
        run.consume(evidence)
    assert not run.rows and not run.report["position_verified"]


def test_read_only_evidence_is_bounded_copied_ordered_and_final(tmp_path):
    store = SequenceEvidence(capacity=1)
    metadata = dict(joint_names=["j"], base_frame="base", link="tool", target_offset=[0, 0, 0])
    store.begin("one", **metadata)
    with pytest.raises(ValueError):
        store.begin("one", **metadata)
    with pytest.raises(ValueError):
        store.append("one", dict(segment=1))
    store.append("one", dict(segment=0, positions=[1]))
    store.get("one")["completed"][0]["positions"][0] = 0
    assert store.get("one")["completed"][0]["positions"] == [1]
    store.finish("one", succeeded=True, stop_confirmed=False)
    assert store.get("one")["status"] == "aborted"
    with pytest.raises(ValueError):
        store.append("one", dict(segment=1))
    store.begin("two", **metadata)
    assert store.get("one") is None


def test_repeated_measurement_is_not_a_runtime_fault_but_lost_delivery_is():
    state = dict(backend="hardware", connected=True, timestamp=time.time(), feedback_frozen=True)
    assert healthy(state) is state
    state["timestamp"] -= 1
    with pytest.raises(RuntimeError):
        healthy(state)


@pytest.mark.parametrize(
    "key",
    ["controller_identity", "sequence_profile", "devices", "activation", "generation", "tool"],
)
def test_review_rejects_changed_installation_before_any_action(key):
    keys = (
        "schema_version source_files mode station_id robot_id camera_id wrist_id tool_id tool "
        "calibration activation ros_domain devices controller server controller_identity generation sequence_profile"
    ).split()
    sealed = dict.fromkeys(keys, "original")
    sealed.update(created_unix=time.time(), blockers=[])
    current = copy.deepcopy(sealed)
    current[key] = "changed"
    with pytest.raises(ValueError, match="改变"):
        review(sealed, digest(sealed), current, None)


def test_generic_preflight_reobserves_board_without_adding_unreviewed_features(
    tmp_path, monkeypatch
):
    """Read-only task integration, with no robot SDK and a seven-joint declaration."""
    from contextlib import nullcontext

    import numpy as np
    from robot_calibration_ros.tcp_verification import sequence_backend as backend
    from robot_calibration_ros.tcp_verification.board import Board
    from robot_calibration_ros.tcp_verification.recipe import DEFAULTS

    monkeypatch.setenv("ROS_DOMAIN_ID", "224")
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    mount, tool, tcp, _, profile = scene()
    profile.update(
        evidence_schema=1,
        start_tolerances=[1e-4] * 7,
        planning_service="plan_sequence_path",
        sequence_action="sequence_move_group",
    )
    names = [f"j{i}" for i in range(7)]
    state = dict(
        instance_id="synthetic",
        positions=[0.0] * 7,
        joint_names=names,
        tcp_pose=mount,
        frames=dict(
            model_sha256="synthetic",
            tcp=dict(mount_frame="mount"),
            tool=dict(position=[0, 0, 0], orientation=[0, 0, 0, 1]),
        ),
    )
    board = Board.__new__(Board)
    board.mount = np.eye(4)
    board.objects = np.array([[0.19, 0.10, 0.10], [0.21, 0.10, 0.10], [0.19, 0.12, 0.10]])
    board.workflow = SimpleNamespace(pattern_sha256="synthetic")
    view = dict(
        reference=dict(
            xyz=board.objects.tolist(),
            board_to_base=np.eye(4).tolist(),
            pose=dict(board_to_camera=np.eye(4).tolist()),
        ),
        targets=[
            dict(index=i, point_m=p.tolist(), board_point_m=p.tolist())
            for i, p in enumerate(board.objects)
        ],
        pattern_sha256="synthetic",
        tilt_deg=0,
    )
    board.freeze = lambda frames: copy.deepcopy(view)
    entry = dict(
        definition=tool, model_binding=dict(model_geometry_sha256="synthetic", joint_names=names)
    )
    source = SimpleNamespace(
        config={},
        station="synthetic",
        root=tmp_path,
        toolkit=None,
        catalog=None,
        defaults=DEFAULTS,
        bindings=lambda: {"robot": "/synthetic"},
        watch_paths=lambda: [],
        calibration=lambda args: (dict(manifest={}, activation=None), entry, []),
        tools=SimpleNamespace(read=lambda: dict(hardware=dict(robot=dict(mount_frame="mount")))),
    )
    devices = {
        key: dict(
            instance_id="synthetic",
            topics=dict(
                state=dict(name="/synthetic/state"),
                image=dict(name="/image"),
                health=dict(name="/health"),
            ),
        )
        for key in ("robot", "camera", "monitor")
    }
    info = dict(
        backend="hardware", instance_id="synthetic", moveit_sequence=profile, joint_names=names
    )
    client = SimpleNamespace(info=lambda: info, _node=None, server_instance="synthetic")
    requests = []

    def preview(message, **kwargs):
        requests.append(message)
        return SimpleNamespace(error_code=SimpleNamespace(val=1))

    # No enable, lease acquisition, custom motion or IK methods are available.
    action = SimpleNamespace(ready=lambda _: True, preview=preview, close=lambda: None)
    monkeypatch.setattr(backend, "Board", lambda *args, **kwargs: board)
    monkeypatch.setattr(backend, "RosRobotClient", lambda **kwargs: nullcontext(client))
    monkeypatch.setattr(backend, "MoveItSequenceClient", lambda *args, **kwargs: action)
    monkeypatch.setattr(backend, "RosImageSource", lambda *args, **kwargs: nullcontext(object()))
    monkeypatch.setattr(backend, "stationary", lambda *args: copy.deepcopy(state))
    monkeypatch.setattr(backend.field, "discovery", lambda *args: nullcontext(lambda: devices))
    monkeypatch.setattr(
        backend.field, "sample", lambda *args: [SimpleNamespace(sequence=1, image=None)]
    )
    monkeypatch.setattr(backend.field, "save_image", lambda *args: None)
    monkeypatch.setattr(backend.field, "plan_files", lambda *args: None)
    monkeypatch.setattr(backend, "ComponentLock", lambda _: SimpleNamespace(close=lambda: None))
    app = backend.SequenceBackend(source)
    job = SimpleNamespace(sha=None, check=lambda: None)
    view["targets"] = view["targets"][:2]
    draft = app.preview(DEFAULTS, job)
    state["positions"][0] += 1e-6
    state["tcp_pose"]["position"][0] += 1e-7
    view["targets"].append(
        dict(index=2, point_m=board.objects[2].tolist(), board_point_m=board.objects[2].tolist())
    )
    with app.session(DEFAULTS, app.directory(), job, reviewed=draft.plan) as (
        current,
        compiled,
        *_,
    ):
        review(draft.plan, digest(draft.plan), current.plan, board)
        assert current.plan["steps"] == draft.plan["steps"]
        assert {s["index"] for s in current.plan["steps"] if s["phase"] == "position"} == {0, 1}
        assert compiled.request.joint_names == tuple(names)
        assert current.plan["start"] != draft.plan["start"]  # Keep the new measured sample.
    assert len(requests) == 2
    assert requests[0] == requests[1]  # Rechecking cannot deform frozen geometry.


def test_observation_pages_keep_the_final_segment_without_prefix_retransmission():
    store = SequenceEvidence()
    store.begin("goal", joint_names=["j"], base_frame="base", link="mount", target_offset=[0, 0, 0])
    for index in range(257):
        store.append("goal", dict(segment=index, timestamp_ms=1000 + index))
    store.finish("goal", succeeded=True, stop_confirmed=True, final_generation=12)
    first = store.get("goal", cursor=0)
    second = store.get("goal", cursor=128)
    last = store.get("goal", cursor=256)
    assert [len(p["completed"]) for p in (first, second, last)] == [128, 128, 1]
    assert last["completed"][0]["segment"] == 256 and last["completed_count"] == 257
    assert last["final_generation"] == 12 and last["stop_confirmed"]
    for invalid in (-1, 258, True):
        with pytest.raises(ValueError):
            store.get("goal", cursor=invalid)


@pytest.mark.parametrize(
    "failure", [None, "missing-result", "unknown-status", "changed-device", "changed-page"]
)
def test_failure_cleanup_preserves_stop_point_and_raw_prefix_without_promoting_success(
    tmp_path, failure
):
    run, evidence = run_fixture(tmp_path)
    mount, _, tcp, _, _ = scene()
    final = dict(
        backend="hardware",
        connected=True,
        timestamp=time.time(),
        enabled=True,
        mode="idle",
        instance_id="synthetic",
        positions=[0.1],
        command_generation=12,
        joint_names=["j"],
        tcp_pose=mount,
        frames=dict(
            tool=dict(position=[0, 0, 0], orientation=[0, 0, 0, 1]), tcp=dict(mount_frame="mount")
        ),
        ros2_control=dict(armed=False, claimed=False, stopping=False),
    )
    run.plan["controller_identity"] = identity(copy.deepcopy(final))
    run.report["status"] = "failed"
    evidence.update(status="aborted", stop_confirmed=True, completed_count=2, final_generation=12)
    # Preserve even a missing endpoint as raw evidence; it must not become a
    # successfully verified point during cleanup after an unrelated failure.
    evidence["completed"][1]["endpoint_observed"] = False
    run.pending = dict(index=42, note="position observed, lift not verified")

    def terminal(_):
        if failure == "missing-result":
            raise TimeoutError("terminal result unavailable")
        return SimpleNamespace(
            status=0 if failure == "unknown-status" else 6,
            result=SimpleNamespace(response=SimpleNamespace(error_code=SimpleNamespace(val=-7))),
        )

    def motion(identifier, *, cursor):
        assert identifier == run.receipt.id
        page = copy.deepcopy(evidence)
        page.update(offset=cursor, completed=page["completed"][cursor : cursor + 1])
        if failure == "changed-page" and cursor:
            page["final_generation"] = 13
        return page

    if failure == "changed-device":
        final["instance_id"] = "replacement"
    run.client = SimpleNamespace(motion=motion, query_state=lambda: final)
    run.receipt.wait = terminal

    def failed_cancel():
        raise RuntimeError("cancel transport unavailable")

    run.receipt.cancel = failed_cancel
    run.request_cancel()
    assert run.report["cancel_error"] == "cancel transport unavailable"
    run.record_stop()
    assert run.report["status"] == "failed" and not run.rows and not run.report["position_verified"]
    assert run.report["stop_confirmed"] is (failure is None)
    if failure == "changed-device":
        assert "final_tcp_m" not in run.report
    else:
        assert run.report["final_tcp_m"] == pytest.approx(tcp["position"])
        assert run.report["final"] == final["positions"]
    if failure in (None, "changed-device"):
        stored = json.loads((tmp_path / "stopped-sequence.json").read_text())
        assert stored["completed"] == evidence["completed"]
        assert run.report["unfinished_point"]["index"] == 42
        assert run.report["observed_segments_at_stop"] == 2
