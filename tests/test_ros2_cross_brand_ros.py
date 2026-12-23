"""One public control workflow, configured for either robot; real DDS, simulated plants."""

import copy
import os
import signal
import socket
import subprocess
import time
import uuid

import pytest

pytestmark = pytest.mark.skipif(
    os.environ.get("ROBOT_TEST_STANDARD_CONTROL") != "1",
    reason="Explicit isolated DDS standard-controller integration required",
)


def wait(check, timeout=8.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        value = check()
        if value:
            return value
        time.sleep(0.025)
    raise AssertionError("Condition did not become true")


@pytest.fixture(params=["piper_control", "nero_control"])
def robot(request, tmp_path):
    from robot_application_toolkit.ros2_control import Ros2ControlTransport
    from robot_application_toolkit.ros_state import RosRobotClient

    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
    assert int(os.environ["ROS_DOMAIN_ID"]) not in (0, 42)
    namespace = "/standard_robot_" + uuid.uuid4().hex[:8]
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    log = tmp_path / "launch.log"
    with log.open("w") as stream:
        process = subprocess.Popen(
            [
                "ros2",
                "launch",
                request.param,
                "control.launch.py",
                "backend:=sim",
                "namespace:=" + namespace,
                "dashboard_port:=" + str(port),
            ],
            cwd=tmp_path,
            stdout=stream,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
    transport = Ros2ControlTransport(namespace, node_name="standard_interface_test")
    client = RosRobotClient(namespace=namespace, timeout=5.0)
    try:
        transport.ready(timeout=12.0)
        wait(lambda: client.state().get("connected"))
        yield transport, client, port
    except Exception:
        print(log.read_text())
        raise
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=12.0)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=3.0)
                pytest.fail("Launch did not shut down cleanly\n" + log.read_text())
        client.close()
        transport.close()
        assert process.returncode == 0, log.read_text()


def completed(client, motion):
    result = wait(
        lambda: (r if (r := client.motion(motion["id"]))["status"] != "running" else None)
    )
    assert result["status"] == "succeeded", result


def test_cartesian_preview_is_available_without_arming_or_claiming(robot):
    t, client, _ = robot
    before = client.query_state()
    assert "cartesian_path_preview" in client.info()["capabilities"]
    preview = client.preview_cartesian_path([before["tcp_pose"]])
    assert preview["frames"] == before["frames"]
    assert preview["start_positions"] == before["positions"]
    assert len(preview["segments"]) == 1 and preview["duration"] >= 1
    after = client.query_state()
    assert after["positions"] == before["positions"]
    assert not after["enabled"] and not after["control_lease"]["active"]
    assert not t.read()["ros2_control"]["armed"]
    assert not t.read()["ros2_control"]["claimed"]


def test_same_joint_cartesian_and_servo_workflow(robot):
    t, client, _ = robot
    state = client.state()
    assert not state["enabled"] and not state["control_lease"]["active"]
    names = state["joint_names"]
    assert t.joint_names == tuple(names)
    client.acquire_control("shared-workflow", ttl_s=30.0)
    client.enable()
    initial = client.state()["positions"]
    assert "per_motion_joint_tolerance" in client.info()["capabilities"]
    observation_target = list(initial)
    observation_target[-1] += 0.025
    observed = client.movej(
        observation_target, duration=1.0, joint_goal_tolerances=[0.08] * len(names)
    )
    completed(client, observed)
    assert observed["joint_goal_tolerances"] == [0.08] * len(names)
    assert client.info()["joint_goal_tolerances"] == [0.01] * len(names)
    # The upper workflow never branches on joint count, robot type, or SDK.
    target = list(initial)
    target[-1] += 0.04
    motion = client.movej(target, duration=0.0)
    assert motion["direct_target"]
    assert motion["joint_goal_tolerances"] == [0.01] * len(names)
    completed(client, motion)
    assert abs(client.state()["positions"][-1] - initial[-1]) > 0.03
    motion = client.movej(initial, duration=0.6)
    assert not motion["direct_target"]
    completed(client, motion)
    pose = copy.deepcopy(client.state()["tcp_pose"])
    pose["position"][0] += 0.002
    completed(client, client.movel(pose, duration=0.6))
    for operation in ("servo_joints", "servo_pose", "servo_twist"):
        before = client.state()
        if operation == "servo_joints":
            target = list(before["positions"])
            target[-1] += 0.03
            payload = dict(positions=target)
        elif operation == "servo_pose":
            pose = copy.deepcopy(before["tcp_pose"])
            pose["position"][0] += 0.002
            payload = dict(pose=pose, frame="base")
        else:
            payload = dict(linear=[0.004, 0.0, 0.0], angular=[0.0, 0.0, 0.0], frame="base")
        until = time.monotonic() + 0.5
        while time.monotonic() < until:
            assert client._rpc(operation, payload)["accepted"]
            time.sleep(0.025)
        assert (
            max(abs(a - b) for a, b in zip(client.state()["positions"], before["positions"]))
            > 0.001
        )
        wait(lambda: not t.read()["command_ready"], timeout=2.0)
        client.acquire_control("after-" + operation, ttl_s=30.0)
        client.enable()
    client.release_control()


def test_dashboard_ros_gateway_controls_same_standard_resources(robot):
    import httpx

    t, client, port = robot
    with httpx.Client(base_url=f"http://127.0.0.1:{port}", timeout=5.0) as web:

        def ready():
            try:
                return web.get("/api/state").status_code == 200
            except httpx.ConnectError:
                return False

        wait(ready)
        assert web.get("/api/info").json()["control_framework"] == "ros2_control"
        lease = web.post(
            "/api/control/acquire", json={"owner": "shared-browser-api", "ttl_s": 30.0}
        ).json()
        web.headers["X-Control-Token"] = lease["token"]
        assert web.post("/api/enable").status_code == 200
        before = client.state()["positions"]
        target = list(before)
        target[-1] += 0.03
        response = web.post("/api/movej", json={"positions": target, "duration": 0.0})
        assert response.status_code == 200, response.text
        completed(client, response.json())
        assert abs(client.state()["positions"][-1] - before[-1]) > 0.02
        assert web.post("/api/stop").status_code == 200
        wait(lambda: not t.read()["command_ready"])
        assert web.post("/api/control/release").status_code == 200


def test_raw_standard_command_fault_is_latched_and_recovers_explicitly(robot):
    """The hardware gate must protect direct ROS publishers as well as the UI."""
    from std_msgs.msg import Float64MultiArray

    t, client, _ = robot
    client.acquire_control("raw-fault-check", ttl_s=30.0)
    client.enable()
    t.select(t.position_controller)
    before = t.read()["positions"]
    bad = list(before)
    bad[-1] = float("nan")
    t.publisher.publish(Float64MultiArray(data=bad))
    wait(lambda: t.read()["errors"] and not t.read()["command_ready"])
    wait(lambda: not t.read()["ros2_control"]["claimed"])
    fault = t.read()["errors"]
    valid = list(before)
    valid[-1] += 0.1
    t.publisher.publish(Float64MultiArray(data=valid))
    time.sleep(0.15)
    assert t.read()["errors"] == fault
    assert max(abs(a - b) for a, b in zip(t.read()["positions"], before)) < 0.003
    client.enable()
    completed(client, client.movej(before, duration=0.0))
    assert not t.read()["errors"]
    client.release_control()


def test_stale_application_heartbeat_generation_cannot_keep_motion_alive(robot):
    t, client, _ = robot
    client.acquire_control("watchdog-check", ttl_s=30.0)
    client.enable()
    target = list(client.state()["positions"])
    target[-1] += 0.3
    motion = client.movej(target, duration=5.0)
    # Rotate ownership while stopped, then resume a direct standard controller.
    # The application's previous generation must no longer renew this gate.
    client.stop()
    wait(lambda: not t.read()["ros2_control"]["claimed"])
    t.watchdog(True)
    t.set_enabled(True)
    t.select(t.position_controller)
    t.position(t.read()["positions"])
    wait(lambda: not t.read()["command_ready"] and t.read()["errors"], timeout=2.0)
    wait(lambda: not t.read()["ros2_control"]["claimed"])
    assert client.motion(motion["id"])["status"] == "cancelled"
    held = t.read()["target_positions"]
    time.sleep(0.15)
    assert t.read()["target_positions"] == held
    # Explicit recovery installs a new generation and does not replay the plan.
    client.enable()
    completed(client, client.movej(client.state()["positions"], duration=0.0))
    client.release_control()


def test_named_tcp_switch_updates_feedback_and_tf_without_joint_commands(robot):
    import numpy as np
    from robot_application_toolkit.tcp_calibration import pose_matrix
    from tf2_msgs.msg import TFMessage

    transport, client, _ = robot
    transforms = []
    sub = transport.node.create_subscription(
        TFMessage, "/tf", lambda msg: transforms.extend(msg.transforms), 10
    )
    try:
        initial = client.state()
        assert initial["frames"]["tcp"]["active"] == "flange"
        client.acquire_control("tcp-configuration-test", ttl_s=30)
        pose = dict(position=[0.02, -0.01, 0.14], orientation=[0, 0, 0, 1])
        frames = client.frames()
        configured = client.configure_frames(
            tcp={"definitions": {"tip": pose}, "active": "tip"}, revision=frames["revision"]
        )
        wait(lambda: client.state()["frames"]["revision"] == configured["revision"])
        after = client.state()
        np.testing.assert_allclose(
            pose_matrix(after["tcp_pose"]),
            pose_matrix(initial["tcp_pose"]) @ pose_matrix(pose),
            atol=1e-10,
        )
        assert after["positions"] == initial["positions"]
        assert after["target_positions"] == initial["target_positions"]
        assert not after["enabled"]
        expected_parent = transport.namespace.strip("/") + "/" + configured["tcp"]["mount_frame"]
        wait(
            lambda: any(
                t.child_frame_id == transport.namespace.strip("/") + "/tcp"
                and t.header.frame_id == expected_parent
                and abs(t.transform.translation.z - 0.14) < 1e-12
                for t in transforms
            )
        )
        with pytest.raises(RuntimeError):
            client.configure_frames(tcp={"active": "flange"}, revision=frames["revision"])
        with pytest.raises(RuntimeError):
            client.configure_frames(tcp={"active": "unknown"}, revision=configured["revision"])
        client.enable()
        client.servo_joints(after["positions"])
        with pytest.raises(RuntimeError):
            client.configure_frames(tcp={"active": "flange"}, revision=configured["revision"])
        with pytest.raises(RuntimeError):
            client.configure_frames(tool=pose)
        client.stop()
        client.release_control()
        client.acquire_control("tcp-after-stop", ttl_s=30)
        wait(
            lambda: not any(
                client.query_state().get("ros2_control", {}).get(key)
                for key in ("armed", "claimed", "stopping")
            )
        )
        frames = client.frames()
        client.configure_frames(tcp={"active": "flange"}, revision=frames["revision"])
        assert client.frames()["tcp"]["active"] == "flange"
        client.release_control()
    finally:
        transport.node.destroy_subscription(sub)
