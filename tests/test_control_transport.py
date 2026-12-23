import json
import threading
import uuid

import pytest
from robot_application_toolkit.control_lease import ControlLease, control_scope
from robot_application_toolkit.control_transport import ControlDispatcher


class Controller:
    def __init__(self):
        self.lease = ControlLease()
        self.moves = []

    def info(self):
        return {"capabilities": ["test"]}

    def acquire_control(self, owner, ttl_s=3):
        return self.lease.acquire(owner, ttl_s)

    def renew_control(self, ttl_s=3):
        return self.lease.renew(ttl_s)

    def movej(self, positions):
        self.lease.require()
        self.moves.append(positions)
        return {"id": "motion", "status": "running"}

    def stop(self):
        self.lease.external_stop()
        return {"stopped": True}


def request(server, operation, payload=None, token="", **updates):
    return dict(
        schema_version=1,
        request_id=uuid.uuid4().hex,
        server_instance=server.instance,
        operation=operation,
        payload_json=json.dumps(payload or {}),
        control_token=token,
        deadline_unix=server.wall_clock() + 2,
        **updates,
    )


def test_shared_commands_require_explicit_server_policy_and_preserve_fences():
    class Shared:
        shared_commands = True

        def __init__(self):
            self.moves = []

        def movej(self, positions):
            self.moves.append(positions)
            return {"id": "first"}

    controller = Shared()
    server = ControlDispatcher(controller, control_scope)
    move = request(server, "movej", {"positions": [0.2]})
    assert server.dispatch(dict(move, server_instance="old"))["code"] == "SERVER_CHANGED"
    assert server.dispatch(dict(move, deadline_unix=server.wall_clock() - 1))["success"] is False
    result = server.dispatch(move)
    assert result["success"] and server.dispatch(move) == result
    assert (
        server.dispatch(dict(move, payload_json='{"positions":[0]}'))["code"]
        == "REQUEST_ID_CONFLICT"
    )
    assert controller.moves == [[0.2]]
    assert server.dispatch(request(server, "acquire_control"))["code"] == "UNSUPPORTED_CAPABILITY"


def test_lease_identity_idempotency_stop_and_restart_fence():
    controller = Controller()
    server = ControlDispatcher(controller, control_scope)
    assert (
        server.dispatch(request(server, "movej", {"positions": [0]}))["code"] == "CONTROL_REQUIRED"
    )
    acquire = request(server, "acquire_control", {"owner": "first"})
    reply = server.dispatch(acquire)
    assert server.dispatch(acquire) == reply
    token = json.loads(reply["result_json"])["token"]
    assert not server.dispatch(request(server, "acquire_control", {"owner": "second"}))["success"]
    move = request(server, "movej", {"positions": [0.1]}, token)
    assert server.dispatch(move)["success"]
    assert server.dispatch(move)["success"]
    assert controller.moves == [[0.1]]
    changed = dict(move, payload_json='{"positions":[0.2]}')
    assert server.dispatch(changed)["code"] == "REQUEST_ID_CONFLICT"
    assert not server.dispatch(request(server, "movej", {"positions": [0.2]}, "wrong"))["success"]
    assert server.dispatch(request(server, "stop"))["success"]
    assert not server.dispatch(request(server, "movej", {"positions": [0.3]}, token))["success"]
    restarted = ControlDispatcher(controller, control_scope)
    assert restarted.dispatch(move)["code"] == "SERVER_CHANGED"
    assert controller.moves == [[0.1]]


@pytest.mark.parametrize(
    "mutation",
    [
        {"deadline_unix": 999},
        {"deadline_unix": 1031},
        {"deadline_unix": float("nan")},
        {"payload_json": '{"positions":[1e999]}'},
        {"payload_json": "[]"},
        {"schema_version": True},
        {"operation": "__getattribute__"},
        {"server_instance": ""},
    ],
)
def test_bad_delayed_and_unfenced_commands_do_not_reach_controller(mutation):
    controller = Controller()
    server = ControlDispatcher(controller, control_scope, wall_clock=lambda: 1000)
    command = request(server, "stop")
    command.update(mutation)
    assert not server.dispatch(command)["success"]


def test_inflight_duplicate_and_query_never_execute_twice():
    controller = Controller()
    entered, finish = threading.Event(), threading.Event()
    calls = []

    def stop():
        calls.append(True)
        entered.set()
        assert finish.wait(3)
        return {"stopped": True}

    controller.stop = stop
    server = ControlDispatcher(controller, control_scope)
    command = request(server, "stop")
    worker = threading.Thread(target=lambda: server.dispatch(command))
    worker.start()
    try:
        assert entered.wait(1)
        assert server.dispatch(command)["code"] == "IN_PROGRESS"
    finally:
        finish.set()
        worker.join(timeout=3)
    status = server.dispatch(
        request(server, "request_status", {"request_id": command["request_id"]})
    )
    assert status["success"] and json.loads(status["result_json"])["success"]
    assert calls == [True]


def test_cache_saturation_cannot_evict_unexpired_commands_and_reexecute_them():
    controller = Controller()
    server = ControlDispatcher(controller, control_scope, capacity=1)
    first = request(server, "stop")
    assert server.dispatch(first)["success"]
    assert server.dispatch(request(server, "stop"))["code"] == "BUSY"
    assert server.dispatch(first)["success"]


def test_bad_result_after_side_effect_is_unknown_and_never_reexecuted():
    controller = Controller()
    calls = []

    def stop():
        calls.append(True)
        return {"invalid": float("nan")}

    controller.stop = stop
    server = ControlDispatcher(controller, control_scope)
    command = request(server, "stop")
    assert server.dispatch(command)["code"] == "RESULT_UNKNOWN"
    assert server.dispatch(command)["code"] == "RESULT_UNKNOWN"
    assert calls == [True]


def test_clock_rollback_cannot_make_old_commands_valid_after_cache_expiry():
    wall, mono = [1000.0], [0.0]
    server = ControlDispatcher(
        Controller(), control_scope, wall_clock=lambda: wall[0], clock=lambda: mono[0]
    )
    command = request(server, "stop")
    mono[0] = 100.0
    assert server.dispatch(command)["code"] == "CLOCK_CHANGED"


@pytest.mark.parametrize(
    "operation",
    [
        "holding_damping",
        "holding_stiffness",
        "holding_stiffness_reduction",
        "holding_gains_accept",
        "holding_derating_adopt",
        "derate_holding_damping",
        "paired_holding_stiffness",
        "paired_holding_damping",
        "holding_effort_reduction",
    ],
)
def test_optional_gain_operations_require_lease_and_are_not_repeated(operation):
    controller = Controller()
    server = ControlDispatcher(controller, control_scope)
    token = controller.acquire_control("gain-client")["token"]
    assert (
        server.dispatch(request(server, operation, token=token))["code"] == "UNSUPPORTED_CAPABILITY"
    )
    calls = []

    def experiment(**payload):
        controller.lease.require()
        calls.append(payload)
        return {"requires_restore": True}

    setattr(controller, operation, experiment)
    assert server.dispatch(request(server, operation))["code"] == "CONTROL_REQUIRED"
    assert not server.dispatch(request(server, operation, token="wrong"))["success"]
    command = request(server, operation, {"experiment_id": "identified-trial"}, token)
    assert server.dispatch(command)["success"]
    assert server.dispatch(command)["success"]
    assert calls == [{"experiment_id": "identified-trial"}]
