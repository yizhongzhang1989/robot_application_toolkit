"""Independent scan node, real DDS/JTC/HTTP and synthetic images; no physical devices."""

import json
import os
import signal
import socket
import subprocess
import sys
import threading
import time
import urllib.request
import uuid
from array import array

import pytest

if os.getenv("ROBOT_TEST_ROS") != "1":
    pytest.skip("Set ROBOT_TEST_ROS=1 in an isolated DDS domain", allow_module_level=True)

import numpy as np
import rclpy
from industry_cv_interfaces.srv import ReconstructionCommand
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from robot_application_toolkit.ros_state import RosRobotClient
from robot_runtime_common.devices import topic_endpoint
from robot_runtime_common.ros_devices import DeviceAnnouncer
from sensor_msgs.msg import Image
from std_msgs.msg import String


def test_standalone_scan_node_records_and_executes_raw_capture(tmp_path):
    assert os.getenv("ROS_LOCALHOST_ONLY") == "1"
    assert int(os.getenv("ROS_DOMAIN_ID", "0")) not in (0, 42)
    station = "scan_test_" + uuid.uuid4().hex[:8]
    namespace = "/" + station + "/arm"
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    processes, logs, announcements = [], [], []
    client = probe = executor = thread = None
    heartbeat_done = threading.Event()
    heartbeat = None
    rclpy.init()

    def launch(name, args):
        log = (tmp_path / (name + ".log")).open("w")
        logs.append(log)
        p = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(p)
        return p

    def wait(check, timeout=15):
        until = time.monotonic() + timeout
        while time.monotonic() < until:
            assert all(p.poll() is None for p in processes), [
                p.read_text() for p in tmp_path.glob("*.log")
            ]
            result = check()
            if result:
                return result
            time.sleep(0.04)
        raise AssertionError([p.read_text() for p in tmp_path.glob("*.log")])

    base = f"http://127.0.0.1:{port}/api/reconstruction/"

    def api(name, payload=None):
        request = urllib.request.Request(
            base + name,
            json.dumps({"request_id": uuid.uuid4().hex, **payload}).encode()
            if payload is not None
            else None,
            {"Content-Type": "application/json"},
        )
        for attempt in range(3):
            try:
                return json.load(urllib.request.urlopen(request, timeout=5))
            except urllib.error.HTTPError as error:
                detail = error.read().decode()
                if (
                    payload is None
                    and error.code == 409
                    and attempt < 2
                    and "selected session changed while reading" in detail
                ):
                    continue  # Refresh this read-only snapshot after the capture-session switch.
                raise RuntimeError(detail) from error

    try:
        launch(
            "robot",
            [
                "ros2",
                "launch",
                "piper_control",
                "control.launch.py",
                "backend:=sim",
                "namespace:=" + namespace,
            ],
        )
        client = RosRobotClient(namespace=namespace, timeout=5)
        wait(lambda: client.info() if client._state else None)
        initial = client.state()
        assert not initial["enabled"] and not initial["control_lease"]["active"]
        probe = rclpy.create_node(station)
        executor = SingleThreadedExecutor()
        executor.add_node(probe)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        announcements.append(
            DeviceAnnouncer(
                probe,
                dict(
                    station_id=station,
                    id="arm",
                    kind="robot",
                    mode="sim",
                    topics={
                        "state": topic_endpoint(
                            namespace + "/state", "std_msgs/msg/String", qos="reliable"
                        )
                    },
                    services={
                        "control": {
                            "name": namespace + "/control",
                            "type": "robot_application_interfaces/srv/Control",
                        }
                    },
                    presentation={"package": "piper_control", "dependency": "piper_control"},
                ),
            )
        )
        raw = probe.create_publisher(Image, "/" + station + "/image", qos_profile_sensor_data)
        health = probe.create_publisher(String, "/" + station + "/health", 1)
        announcements.append(
            DeviceAnnouncer(
                probe,
                dict(
                    station_id=station,
                    id="camera",
                    kind="camera",
                    mode="sim",
                    topics={
                        "image": topic_endpoint("/" + station + "/image", "sensor_msgs/msg/Image"),
                        "health": topic_endpoint(
                            "/" + station + "/health", "std_msgs/msg/String", qos="reliable"
                        ),
                    },
                ),
            )
        )
        sequence = [0]

        def publish():
            sequence[0] += 1
            image = np.full((120, 160, 3), (10, 70, 120), np.uint8)
            image[0, :4, 0] = np.frombuffer(sequence[0].to_bytes(4, "little"), np.uint8)
            message = Image(
                height=120, width=160, encoding="bgr8", step=480, data=array("B", image.tobytes())
            )
            message.header.stamp = probe.get_clock().now().to_msg()
            raw.publish(message)
            health.publish(String(data=json.dumps(dict(mode="sim", ready=True))))

        probe.create_timer(0.03, publish)
        launch(
            "scan",
            [
                "ros2",
                "launch",
                "robot_calibration_ros",
                "reconstruction.launch.py",
                "station_id:=" + station,
                "namespace:=" + station,
                "mode:=sim",
                "data_dir:=" + str(tmp_path / "records"),
                "dashboard_port:=" + str(port),
                "python:=" + sys.executable,
            ],
        )
        rpc = probe.create_client(
            ReconstructionCommand, "/" + station + "/gaussian_reconstruction/command"
        )
        assert rpc.wait_for_service(timeout_sec=15), (tmp_path / "scan.log").read_text()
        wait(lambda: len(api("state")["robots"]) == 1 and len(api("state")["cameras"]) == 1)
        assert not client.state()["enabled"]  # Discovery and dashboard did not enable the plant.
        future = rpc.call_async(ReconstructionCommand.Request(schema_version=1, operation="state"))
        wait(future.done)
        assert future.result().success
        wrong = rpc.call_async(
            ReconstructionCommand.Request(
                schema_version=1,
                operation="create",
                server_instance="old",
                deadline_unix=time.time() + 5,
            )
        )
        wait(wrong.done)
        assert not wrong.result().success
        value = api("create", dict(robot_id="arm", camera_id="camera", name="board-free scan"))
        identity = dict(robot_id="arm", camera_id="camera", session_id=value["id"])
        client.acquire_control("scan-teaching-test", ttl_s=30)
        client.enable()
        names = client.info()["joint_names"]
        q = client.state()["positions"]
        limits = client.info()["joint_limits"]
        q = [min(limit["upper"] - 0.2, max(limit["lower"] + 0.2, x)) for x, limit in zip(q, limits)]
        for offset in (0.0, 0.04, 0.08):
            target = list(q)
            target[0] += offset
            motion = client.movej(target, duration=4.0)
            wait(lambda: client.motion(motion["id"])["status"] == "succeeded", timeout=10)
            wait(lambda: max(abs(v) for v in client.state()["velocities"]) < 0.01)
            api("record_point", identity)
        client.release_control()
        # The command reply can precede the scan node's next state subscription.
        wait(lambda: api("state")["robots"][0]["state"]["control_lease"]["active"] is False)
        plan = api("plan_teaching", identity)
        assert len(plan["waypoints"]) == 3
        assert plan["waypoints"][0]["joint_names"] == names
        key = api("acquire", dict(robot_id="arm", interlock_confirmed=True))["session_key"]
        control = dict(robot_id="arm", session_key=key)

        def beat():
            while not heartbeat_done.wait(0.15):
                try:
                    api("heartbeat", control)
                except RuntimeError:
                    return  # Server deliberately releases ownership after acquisition.

        heartbeat = threading.Thread(target=beat, daemon=True)
        heartbeat.start()
        api("teach", {**control, "operation": "enable"})
        wait(lambda: api("state")["robots"][0]["state"]["command_ready"] is True)
        job = api("run_teaching", {**identity, **control, "setup_confirmed": True, "solve": False})
        finished = wait(
            lambda: (s if (s := api("state"))["job"]["status"] != "running" else None), timeout=35
        )
        assert finished["job"]["id"] == job["id"]
        assert finished["job"]["status"] == "succeeded", finished["job"]
        samples = finished["selected"]["samples"]
        assert len(samples) == 3 and len({s["image_sha256"] for s in samples}) == 3
        assert all("observation" not in s and s["after"]["joint_names"] == names for s in samples)
        assert not client.state()["control_lease"]["active"]
        page = urllib.request.urlopen(f"http://127.0.0.1:{port}/").read().decode()
        assert "工作区域重建" in page and "dashboard.js" in page
    finally:
        heartbeat_done.set()
        if heartbeat:
            heartbeat.join(timeout=3)
        if client:
            client.close()
        for process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=5)
                    pytest.fail("isolated scan process did not stop cleanly")
            assert process.returncode == 0
        for announcement in announcements:
            announcement.close()
        if executor:
            executor.shutdown(timeout_sec=3)
        if thread:
            thread.join(timeout=3)
        if probe:
            probe.destroy_node()
        rclpy.try_shutdown()
        for log in logs:
            log.close()
