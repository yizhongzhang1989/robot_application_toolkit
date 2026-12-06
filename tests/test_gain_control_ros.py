"""Isolated DDS routing with a lease-checking recorder, never a hardware controller."""

import threading

import pytest

rclpy = pytest.importorskip("rclpy")
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from robot_application_toolkit.ros_control import RosControlServer
from robot_application_toolkit.ros_state import RosRobotClient
from test_control_transport import Controller

pytestmark = pytest.mark.ros


def test_optional_gain_operations_use_ros_with_no_http_fallback(monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", "186")

    def no_http(*args, **kwargs):
        raise AssertionError("HTTP must not be used by ROS client")

    monkeypatch.setattr("robot_application_toolkit.client.urlopen", no_http)
    controller = Controller()
    calls = []

    def record(operation):
        def call(**payload):
            controller.lease.require()
            calls.append((operation, payload))
            return {"requires_restore": True}

        return call

    for operation in (
        "hold_reference",
        "holding_damping",
        "holding_stiffness",
        "holding_stiffness_reduction",
        "holding_gains_accept",
        "holding_derating_adopt",
        "derate_holding_damping",
        "paired_holding_stiffness",
        "paired_holding_damping",
        "holding_effort_reduction",
    ):
        setattr(controller, operation, record(operation))
    context = Context()
    rclpy.init(context=context)
    node = rclpy.create_node("gain_contract_test", namespace="/test_gain", context=context)
    server = RosControlServer(node, controller)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    client = RosRobotClient(namespace="/test_gain", timeout=3)
    try:
        with pytest.raises(RuntimeError, match="CONTROL_REQUIRED"):
            client.holding_damping([1] * 6)
        with pytest.raises(RuntimeError, match="CONTROL_REQUIRED"):
            client.hold_reference("capture", {"pid": 1}, [0.0] * 6)
        with pytest.raises(RuntimeError, match="CONTROL_REQUIRED"):
            client.paired_holding_stiffness([2] * 6, {"pid": 1}, [3] * 6)
        with pytest.raises(RuntimeError, match="CONTROL_REQUIRED"):
            client.paired_holding_damping([1] * 6, {"pid": 1}, [3] * 6)
        with pytest.raises(RuntimeError, match="CONTROL_REQUIRED"):
            client.holding_effort_reduction(1, 0.4, {"pid": 1}, [3] * 6)
        with pytest.raises(RuntimeError, match="CONTROL_REQUIRED"):
            client.holding_derating_adopt("trial", [2] * 6, [0.3] * 6, {"pid": 1})
        assert calls == []
        client.acquire_control("dds-gain-client", 30)
        identity = {"pid": 1}
        client.holding_damping([1] * 6)
        client.restore_holding_gains()
        client.holding_stiffness([2] * 6, identity)
        client.holding_stiffness_reduction([1] * 6, identity)
        client.holding_gains_accept("trial", [2] * 6, [1] * 6, identity)
        assert [x[0] for x in calls] == [
            "holding_damping",
            "holding_damping",
            "holding_stiffness",
            "holding_stiffness_reduction",
            "holding_gains_accept",
        ]
        assert calls[1][1] == dict(duration_s=4.0, disabled_reset=False, restore=True)
        assert calls[-1][1]["experiment_id"] == "trial"
        client.holding_derating_adopt("derated", [2] * 6, [0.3] * 6, identity)
        assert calls[-1] == (
            "holding_derating_adopt",
            dict(
                experiment_id="derated",
                target_kp=[2] * 6,
                target_kd=[0.3] * 6,
                native_identity=identity,
                observation_s=300.0,
            ),
        )
        client.derate_holding_damping([1] * 6, identity, [2] * 6, resume_id="saved")
        assert calls[-1] == (
            "derate_holding_damping",
            dict(
                target_kd=[1] * 6,
                native_identity=identity,
                effort_limits=[2] * 6,
                duration_s=30.0,
                resume_id="saved",
            ),
        )
        limits = [0.02, 0.02, 0.02, 0.9, 0.2, 0.02]
        client.derate_holding_damping([1] * 6, identity, [2] * 6, velocity_limits=limits)
        assert calls[-1][1]["velocity_limits"] == limits
        client.derate_holding_damping([0.5] * 6, identity, [2] * 6, resume_id="saved", extend=True)
        assert calls[-1][1]["extend"] is True and calls[-1][1]["resume_id"] == "saved"
        frames = [dict(can_id=0x15A + i, data=bytes(range(8))) for i in range(6)]
        client.paired_holding_stiffness([2] * 6, identity, [3] * 6, frames)
        assert calls[-1][0] == "paired_holding_stiffness"
        assert calls[-1][1]["reference_frames"][0]["data"] == list(range(8))
        client.paired_holding_stiffness([2] * 6, identity, [3] * 6, resume_id="saved", restore=True)
        assert calls[-1][1]["resume_id"] == "saved" and calls[-1][1]["restore"] is True
        assert calls[-1][1]["reference_frames"] is None
        client.paired_holding_damping([1] * 6, identity, [3] * 6, frames)
        assert calls[-1][0] == "paired_holding_damping"
        assert calls[-1][1]["reference_frames"][0]["data"] == list(range(8))
        client.paired_holding_damping([1] * 6, identity, [3] * 6, resume_id="saved", restore=True)
        assert calls[-1][1]["resume_id"] == "saved" and calls[-1][1]["restore"] is True
        assert calls[-1][1]["reference_frames"] is None
        client.holding_effort_reduction(1, 0.4, identity, [3] * 6, frames, duration_s=10.0)
        assert calls[-1][0] == "holding_effort_reduction"
        assert calls[-1][1]["joint"] == 1 and calls[-1][1]["target_equivalent_nm"] == 0.4
        assert calls[-1][1]["reference_frames"][0]["data"] == list(range(8))
        client.holding_effort_reduction(1, 0.4, identity, [3] * 6, resume_id="saved", restore=True)
        assert calls[-1][1]["resume_id"] == "saved" and calls[-1][1]["restore"] is True
        assert calls[-1][1]["reference_frames"] is None
        client.hold_reference("capture", identity, [0.0] * 6, excursion_limit_rad=0.01)
        assert calls[-1] == (
            "hold_reference",
            dict(
                action="capture",
                native_identity=identity,
                expected_actuator_target=[0.0] * 6,
                excursion_limit_rad=0.01,
            ),
        )
        axes = [False, False, True, False, False, False]
        client.hold_reference("capture", identity, [0.0] * 6, recenter_integral=axes)
        assert calls[-1] == (
            "hold_reference",
            dict(
                action="capture",
                native_identity=identity,
                expected_actuator_target=[0.0] * 6,
                excursion_limit_rad=0.15,
                recenter_integral=axes,
            ),
        )
    finally:
        client.close()
        executor.shutdown()
        thread.join(timeout=3)
        server.close()
        node.destroy_node()
        context.shutdown()
