import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import pytest
from robot_application_toolkit import RobotClient
from robot_application_toolkit.check import validate_snapshot


@pytest.fixture
def endpoint():
    calls = []

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            calls.append(("GET", self.path, None))
            body = {"status": "succeeded", "id": "test"}
            if self.path.endswith("bad"):
                self.send_response(409)
                body = {"detail": "busy"}
            else:
                self.send_response(200)
            self.end_headers()
            if self.path.endswith("nan"):
                payload = b'{"position":NaN}'
            elif self.path.endswith("overflow"):
                payload = b'{"position":1e999}'
            else:
                payload = json.dumps(body).encode()
            self.wfile.write(payload)

        def do_POST(self):
            length = int(self.headers.get("Content-Length", 0))
            payload = json.loads(self.rfile.read(length)) if length else None
            calls.append(("POST", self.path, payload))
            self.send_response(200)
            self.end_headers()
            self.wfile.write(b'{"accepted": true}')

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        yield RobotClient(f"http://127.0.0.1:{server.server_port}"), calls
    finally:
        server.shutdown()
        server.server_close()
        thread.join()


def test_client_has_no_connect_or_close_side_effects(endpoint):
    client, calls = endpoint
    with client:
        client.info()
        client.state()
    assert [c[:2] for c in calls] == [("GET", "/api/info"), ("GET", "/api/state")]


def test_optional_integral_recenter_preserves_legacy_wire_request(endpoint):
    client, calls = endpoint
    client.hold_reference("capture", {"pid": 1}, [0.0] * 6)
    legacy = dict(
        action="capture",
        native_identity={"pid": 1},
        expected_actuator_target=[0.0] * 6,
        excursion_limit_rad=0.15,
    )
    assert calls[-1] == ("POST", "/api/experimental/hold-reference", legacy)
    axes = [False, False, True, False, False, False]
    client.hold_reference("capture", {"pid": 1}, [0.0] * 6, recenter_integral=axes)
    assert calls[-1] == (
        "POST",
        "/api/experimental/hold-reference",
        dict(legacy, recenter_integral=axes),
    )
    for bad in (True, [], [False] * 5, [0] * 6, ["false"] * 6):
        with pytest.raises(ValueError, match="six booleans"):
            client.hold_reference("capture", {"pid": 1}, [0.0] * 6, recenter_integral=bad)
    assert len(calls) == 2


def test_optional_settings_are_explicit_and_revision_guarded(endpoint):
    client, calls = endpoint
    client.settings()
    client.configure_settings({"motion.goal_settle_time": 0.3}, revision=7)
    assert calls == [
        ("GET", "/api/settings", None),
        (
            "POST",
            "/api/settings",
            {"changes": {"motion.goal_settle_time": 0.3}, "revision": 7},
        ),
    ]
    with pytest.raises(ValueError):
        client.configure_settings({"motion.goal_settle_time": float("nan")}, revision=7)
    assert len(calls) == 2


def test_wire_format_wait_and_errors(endpoint):
    client, calls = endpoint
    client.servo_twist([0.01, 0, 0], frame="tool")
    assert calls[-1] == (
        "POST",
        "/api/stream/twist",
        {"linear": [0.01, 0, 0], "angular": [0, 0, 0], "frame": "tool"},
    )
    assert client.wait({"id": "test"}, timeout=1)["status"] == "succeeded"
    with pytest.raises(RuntimeError, match="409.*busy"):
        client.motion("bad")
    with pytest.raises(ValueError, match="Non-finite JSON"):
        client.motion("nan")
    with pytest.raises(ValueError, match="Non-finite JSON"):
        client.motion("overflow")
    before = len(calls)
    with pytest.raises(ValueError):
        client.servo_twist([float("nan"), 0, 0])
    assert len(calls) == before


@pytest.mark.parametrize("joints", [6, 7, 12])
def test_snapshot_is_independent_of_joint_count(joints):
    names = [f"joint_{n}" for n in range(joints)]
    info = dict(
        api_version="1.0",
        joint_names=names,
        capabilities=["servo_twist"],
        stream_timeout=0.2,
        control_rate_hz=200,
        joint_limits=[dict(lower=-1, upper=1, velocity=1)] * joints,
    )
    state = dict(
        joint_names=names,
        positions=[0] * joints,
        velocities=[0] * joints,
        efforts=[0] * joints,
        target_positions=[0] * joints,
        enabled=False,
        connected=True,
        errors=[],
        feedback_age=0,
        tcp_pose=dict(position=[0, 0, 0], orientation=[0, 0, 0, 1]),
    )
    assert validate_snapshot(info, state) == []
    state["positions"][0] = float("nan")
    state["tcp_pose"]["orientation"] = [0] * 4
    assert len(validate_snapshot(info, state)) == 2


def test_gain_experiments_use_explicit_http_operations(endpoint):
    client, calls = endpoint
    identity = {"pid": 1}
    client.holding_damping([1] * 6)
    client.restore_holding_gains()
    client.holding_stiffness([2] * 6, identity)
    client.holding_stiffness_reduction([1] * 6, identity)
    client.holding_gains_accept("trial", [2] * 6, [1] * 6, identity)
    assert [call[1] for call in calls] == [
        "/api/experimental/holding-damping",
        "/api/experimental/holding-damping/restore",
        "/api/experimental/holding-stiffness",
        "/api/experimental/holding-stiffness-reduction",
        "/api/experimental/holding-gains/accept",
    ]
    assert calls[-1][2] == dict(
        experiment_id="trial",
        target_kp=[2] * 6,
        target_kd=[1] * 6,
        native_identity=identity,
        observation_s=5.0,
    )


def test_derating_passes_explicit_limits_and_resume_identity(endpoint):
    client, calls = endpoint
    identity = {"pid": 1}
    client.derate_holding_damping([1] * 6, identity, [2] * 6, resume_id="saved")
    assert calls[-1][1] == "/api/experimental/holding-damping/derate"
    assert calls[-1][2] == dict(
        target_kd=[1] * 6,
        native_identity=identity,
        effort_limits=[2] * 6,
        duration_s=30.0,
        resume_id="saved",
    )


def test_derating_transmits_explicit_velocity_envelope_without_selecting_it(endpoint):
    client, calls = endpoint
    limits = [0.02, 0.02, 0.02, 0.9, 0.2, 0.02]
    client.derate_holding_damping([1] * 6, {"pid": 1}, [2] * 6, velocity_limits=limits)
    assert calls[-1][2]["velocity_limits"] == limits


def test_paired_stiffness_serializes_native_bytes_and_explicit_recovery(endpoint):
    client, calls = endpoint
    frames = [dict(can_id=0x15A + i, data=bytes(range(8))) for i in range(6)]
    client.paired_holding_stiffness([2] * 6, {"pid": 1}, [3] * 6, frames)
    assert calls[-1][1] == "/api/experimental/holding-stiffness/paired"
    assert calls[-1][2]["reference_frames"][0]["data"] == list(range(8))
    assert calls[-1][2]["resume_id"] is None and calls[-1][2]["restore"] is False
    client.paired_holding_stiffness([2] * 6, {"pid": 1}, [3] * 6, resume_id="saved", restore=True)
    assert calls[-1][2]["reference_frames"] is None
    assert calls[-1][2]["resume_id"] == "saved" and calls[-1][2]["restore"] is True


def test_paired_damping_serializes_native_bytes_and_explicit_recovery(endpoint):
    client, calls = endpoint
    frames = [dict(can_id=0x15A + i, data=bytes(range(8))) for i in range(6)]
    client.paired_holding_damping([2] * 6, {"pid": 1}, [3] * 6, frames)
    assert calls[-1][1] == "/api/experimental/holding-damping/paired"
    assert calls[-1][2]["reference_frames"][0]["data"] == list(range(8))
    assert calls[-1][2]["resume_id"] is None and calls[-1][2]["restore"] is False
    client.paired_holding_damping([2] * 6, {"pid": 1}, [3] * 6, resume_id="saved", restore=True)
    assert calls[-1][2]["reference_frames"] is None
    assert calls[-1][2]["resume_id"] == "saved" and calls[-1][2]["restore"] is True


def test_effort_reduction_transmits_signed_endpoint_and_explicit_recovery(endpoint):
    client, calls = endpoint
    frames = [dict(can_id=0x15A + i, data=bytes(range(8))) for i in range(6)]
    client.holding_effort_reduction(2, -0.4, {"pid": 1}, [3] * 6, frames, duration_s=10.0)
    assert calls[-1][1] == "/api/experimental/holding-effort-reduction"
    assert calls[-1][2] == dict(
        joint=2,
        target_equivalent_nm=-0.4,
        native_identity={"pid": 1},
        effort_limits=[3] * 6,
        reference_frames=[dict(can_id=f["can_id"], data=list(f["data"])) for f in frames],
        duration_s=10.0,
        resume_id=None,
        restore=False,
    )
    client.holding_effort_reduction(2, -0.4, {"pid": 1}, [3] * 6, resume_id="saved", restore=True)
    assert calls[-1][2]["reference_frames"] is None
    assert calls[-1][2]["resume_id"] == "saved" and calls[-1][2]["restore"] is True
