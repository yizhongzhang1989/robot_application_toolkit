import copy
import time

import pytest
from robot_application_toolkit.console_control import ConsoleControl


class Client:
    def __init__(self):
        self.control_token = None
        self.events = []
        self.value = dict(
            backend="simulation",
            connected=True,
            errors=[],
            mode="idle",
            feedback_age=0.01,
            enabled=False,
            command_ready=False,
            frames={"revision": 1},
            positions=[0.0],
            joint_names=["j1"],
            control_lease={"active": False, "owner": None},
        )

    def state(self):
        return copy.deepcopy(self.value)

    query_state = state

    def info(self):
        return {"capabilities": ["movej"], "joint_limits": [{"lower": -1, "upper": 1}]}

    def acquire_control(self, owner, ttl_s):
        self.events.append("acquire")
        self.value["control_lease"] = {"active": True, "owner": owner}
        self.control_token = "test-token"

    def renew_control(self, ttl_s):
        self.events.append("renew")

    def enable(self):
        self.events.append("enable")
        self.value.update(enabled=True, command_ready=True)
        return self.state()

    def movej(self, target, duration):
        self.events.append(("movej", target))
        return {"id": "motion", "status": "accepted"}

    def fork(self, timeout):
        original = self

        class Fork:
            control_token = None

            def __enter__(self):
                return self

            def __exit__(self, *args):
                pass

            def query_state(self):
                return original.state()

            def stop(self):
                original.events.append("external_stop")
                original.value["control_lease"] = {"active": False, "owner": None}
                original.value["mode"] = "idle"

        return Fork()


def until(predicate):
    deadline = time.monotonic() + 2
    while not predicate():
        assert time.monotonic() < deadline
        time.sleep(0.01)


def test_observation_hold_freezes_measured_joints_and_retains_lease():
    client = Client()
    client.value.update(velocities=[0.0], positions=[0.123], timestamp=time.time())
    original = client.info
    client.info = lambda: {**original(), "capabilities": ["movej", "ros2_control"]}
    calls = []

    def movej(target, duration):
        calls.append((list(target), duration))
        return {"id": "hold", "status": "running", "direct_target": False}

    client.movej = movej
    control = ConsoleControl(client, "sim")
    try:
        key = control.acquire(interlock_confirmed=True)
        control.execute(key, "enable")
        held = control.execute(key, "hold_observation")
        assert calls == [([0.123], 0.3)]
        assert held["measured_target"]["positions"] == [0.123]
        assert client.value["control_lease"]["owner"] == control.owner
        for velocity in ([0.03], [float("nan")], []):
            client.value["velocities"] = velocity
            with pytest.raises(RuntimeError, match="settle|velocity"):
                control.execute(key, "hold_observation")
        assert len(calls) == 1
    finally:
        control.close()


def test_control_acquisition_is_passive_and_commands_require_identity():
    client = Client()
    control = ConsoleControl(client, "sim")
    try:
        with pytest.raises(ValueError):
            control.acquire(interlock_confirmed=False)
        key = control.acquire(interlock_confirmed=True)
        assert client.events == ["acquire"]
        with pytest.raises(RuntimeError, match="session"):
            control.execute("wrong", "enable")
        with pytest.raises(RuntimeError, match="enable"):
            control.execute(key, "joint_step", {"joint": 0, "delta": 0.02})
        control.execute(key, "enable")
        control.execute(key, "joint_step", {"joint": 0, "delta": 0.02})
        assert client.events[-1] == ("movej", [0.02])
        with pytest.raises(RuntimeError, match="freedrive"):
            control.execute(key, "freedrive", {"enabled": True})
        control.stop()
        assert client.events[-1] == "external_stop"
        with pytest.raises(RuntimeError):
            control.execute(key, "enable")
    finally:
        control.close()


def test_expired_browser_heartbeat_stops_and_never_automatically_reacquires():
    client = Client()
    now = [0.0]
    control = ConsoleControl(client, "sim", clock=lambda: now[0])
    try:
        control.acquire(interlock_confirmed=True)
        now[0] = 2
        until(lambda: "external_stop" in client.events)
        assert not control.snapshot()["active"]
        with pytest.raises(RuntimeError, match="recovery"):
            control.acquire(interlock_confirmed=True)
        assert control.acknowledge()["motion_resumed"] is False
        assert client.events.count("acquire") == 1
    finally:
        control.close()


def test_ownership_loss_never_stops_the_new_owner_and_changed_frames_interrupt():
    client = Client()
    control = ConsoleControl(client, "sim")
    try:
        control.acquire(interlock_confirmed=True)
        client.value["control_lease"] = {"active": True, "owner": "other"}
        until(lambda: not control.snapshot()["active"])
        assert "external_stop" not in client.events
        client.value["control_lease"] = {"active": False, "owner": None}
        control.acknowledge()
        control.acquire(interlock_confirmed=True)
        client.value["frames"]["revision"] = 2
        until(lambda: "external_stop" in client.events)
        assert control.snapshot()["fault"]
    finally:
        control.close()


def test_fault_feedback_remains_observable_but_never_authorizes_control():
    from robot_application_toolkit.console_control import fresh_state

    client = Client()
    client.value.update(mode="fault", errors=["hardware alarm"])
    assert fresh_state(client, "sim", require_healthy=False)["errors"] == ["hardware alarm"]
    with pytest.raises(RuntimeError, match="fault-free") as rejected:
        fresh_state(client, "sim")
    assert "mode=fault" in str(rejected.value)
    assert "feedback_age=0.01" in str(rejected.value)
    assert "hardware alarm" in str(rejected.value)
    control = ConsoleControl(client, "sim")
    try:
        with pytest.raises(RuntimeError, match="fault-free"):
            control.acquire(interlock_confirmed=True)
        assert client.events == []
    finally:
        control.close()


def test_released_physical_teaching_requires_explicit_enable_before_recorded_motion():
    client = Client()
    client.value.update(
        mode="physical_teach_released",
        physical_teach=dict(active=False, pending=True),
        ros2_control=dict(armed=False, claimed=False),
    )
    control = ConsoleControl(client, "sim")
    try:
        assert control.acknowledge()["motion_resumed"] is False
        key = control.acquire(interlock_confirmed=True)
        assert client.events == ["acquire"]
        target = {"positions": [0.2], "joint_names": ["j1"]}
        with pytest.raises(RuntimeError, match="enable"):
            control.execute(key, "move_joints", target)
        control.execute(key, "enable")
        client.value.update(mode="idle", physical_teach=dict(active=False, pending=False))
        control.execute(key, "move_joints", target)
        assert client.events[-1] == ("movej", [0.2])
        for invalid in [
            dict(target, joint_names=["other"]),
            dict(target, positions=[2.0]),
            dict(target, positions=[float("nan")]),
        ]:
            with pytest.raises(ValueError):
                control.execute(key, "move_joints", invalid)
    finally:
        control.close()


@pytest.mark.parametrize(
    "changes",
    [
        {"physical_teach": {"active": True, "pending": True}},
        {"ros2_control": {"armed": True, "claimed": False}},
        {"ros2_control": {"armed": False, "claimed": True}},
        {"command_ready": True},
    ],
)
def test_unconfirmed_physical_release_cannot_acquire(changes):
    client = Client()
    client.value.update(
        mode="physical_teach_released",
        physical_teach=dict(active=False, pending=True),
        ros2_control=dict(armed=False, claimed=False),
    )
    client.value.update(changes)
    control = ConsoleControl(client, "sim")
    try:
        with pytest.raises(RuntimeError, match="idle"):
            control.acquire(interlock_confirmed=True)
        assert client.events == []
    finally:
        control.close()
