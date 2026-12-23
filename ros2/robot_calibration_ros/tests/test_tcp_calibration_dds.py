"""Isolated real DDS, HTTP and Chromium. Synthetic feedback only; no hardware."""

import copy
import json
import os
import signal
import socket
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request
import uuid
from array import array
from importlib.util import find_spec
from pathlib import Path

import pytest

if os.getenv("ROBOT_TEST_ROS") != "1":
    pytest.skip("Set ROBOT_TEST_ROS=1 in an isolated DDS domain", allow_module_level=True)

import numpy as np
import rclpy
from industry_cv_interfaces.srv import CalibrationCommand
from playwright.sync_api import expect, sync_playwright
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from robot_application_interfaces.srv import Control
from robot_application_toolkit.tool_geometry import pose_matrix
from robot_runtime_common.devices import topic_endpoint
from robot_runtime_common.ros_devices import DeviceAnnouncer
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Image
from std_msgs.msg import String


def wait(check, timeout=15):
    until = time.monotonic() + timeout
    while time.monotonic() < until:
        try:
            value = check()
            if value:
                return value
        except (OSError, ValueError, KeyError):
            pass
        time.sleep(0.05)
    raise AssertionError("condition timed out")


@pytest.mark.parametrize("declared_info", [True, False])
def test_tcp_workflow_browser_and_readonly_failures(tmp_path, declared_info):
    assert os.getenv("ROS_LOCALHOST_ONLY") == "1"
    assert int(os.environ["ROS_DOMAIN_ID"]) not in (0, 42)
    station = "tcp_test_" + uuid.uuid4().hex[:8]
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    base = f"http://127.0.0.1:{port}"
    # A tiny articulated fixture tests the real loader without assuming a robot model.
    package = tmp_path / "tcp_view_fixture"
    package.mkdir()
    (package / "__init__.py").write_text("")
    model = package / "assets/model"
    model.mkdir(parents=True)
    links = (
        '<link name="base"><visual><geometry><box size=".12 .12 .04"/></geometry></visual></link>'
    )
    for i in range(6):
        parent = "base" if i == 0 else f"link{i - 1}"
        links += (
            f'<link name="link{i}"><visual><origin xyz="0 0 .04"/>'
            '<geometry><box size=".035 .035 .08"/></geometry></visual></link>'
            f'<joint name="j{i}" type="continuous"><parent link="{parent}"/>'
            f'<child link="link{i}"/><origin xyz="0 0 .08"/><axis xyz="0 1 0"/></joint>'
        )
    (model / "model.urdf").write_text('<robot name="tcp_fixture">' + links + "</robot>")
    (package / "web").mkdir()
    vendor = os.environ.get("TCP_TEST_VENDOR")
    if not vendor:
        vendor = Path(find_spec("piper_control").origin).resolve().parent / "web/vendor"
    (package / "web/vendor").symlink_to(vendor, target_is_directory=True)
    rclpy.init()
    probe = rclpy.create_node(station)
    executor = SingleThreadedExecutor()
    executor.add_node(probe)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    topic, control_topic = f"/{station}/robot/state", f"/{station}/robot/control"
    publisher = probe.create_publisher(String, topic, 1)
    image_topic, health_topic = f"/{station}/camera/image", f"/{station}/camera/health"
    images = probe.create_publisher(Image, image_topic, qos_profile_sensor_data)
    health = probe.create_publisher(String, health_topic, 1)
    commands, statuses = [], []
    lock = threading.Lock()
    current = dict(
        index=0,
        motion=False,
        paused=False,
        revision=1,
        shift=0.0,
        scara=False,
        lease=False,
        drag="",
        stale=False,
        fault=False,
        missing_pose=False,
        missing_positions=False,
    )
    point, reference = np.array([0.032, -0.015, 0.173]), np.array([0.45, 0.1, 0.2])
    tool = dict(
        position=[0.01, -0.02, 0.10],
        orientation=Rotation.from_euler("xyz", [0.1, 0.2, 0.3]).as_quat().tolist(),
    )

    def control(request, response):
        commands.append(request.operation)
        response.request_id, response.server_instance = request.request_id, "fixture"
        response.success = request.operation == "info"
        response.result_json = json.dumps(
            dict(base_frame="base", name="TCP fixture", angle_offsets=[0.0] * 6)
        )
        return response

    service = probe.create_service(Control, control_topic, control)
    announce = DeviceAnnouncer(
        probe,
        dict(
            station_id=station,
            id="robot",
            kind="robot",
            mode="sim",
            topics=dict(state=topic_endpoint(topic, "std_msgs/msg/String", qos="reliable")),
            services=dict(
                control=dict(name=control_topic, type="robot_application_interfaces/srv/Control")
            ),
            information=dict(base_frame="base") if declared_info else {},
            presentation=dict(package="tcp_view_fixture") if declared_info else {},
        ),
    )
    camera = DeviceAnnouncer(
        probe,
        dict(
            station_id=station,
            id="camera",
            kind="camera",
            mode="sim",
            topics=dict(
                image=topic_endpoint(image_topic, "sensor_msgs/msg/Image"),
                health=topic_endpoint(health_topic, "std_msgs/msg/String", qos="reliable"),
            ),
        ),
    )
    probe.create_subscription(
        String,
        f"/{station}/tcp_calibration/status",
        lambda msg: statuses.append(json.loads(msg.data)),
        1,
    )

    def publish():
        with lock:
            c = copy.deepcopy(current)
        pixels = np.full((240, 320, 3), [80, 100, 120], np.uint8)
        image = Image()
        image.header.stamp = probe.get_clock().now().to_msg()
        image.width, image.height, image.step, image.encoding = 320, 240, 960, "bgr8"
        image.data = array("B", pixels.tobytes())
        images.publish(image)
        health.publish(String(data=json.dumps(dict(mode="sim", ready=True))))
        if c["paused"]:
            return
        angles = (
            [0, 0, c["index"] * 0.2]
            if c["scara"]
            else np.random.default_rng(c["index"]).uniform(-0.7, 0.7, 3)
        )
        rotation = Rotation.from_euler("xyz", angles).as_matrix()
        flange = np.eye(4)
        flange[:3, :3], flange[:3, 3] = rotation, reference - rotation @ point
        tcp = flange @ pose_matrix(tool)
        tcp[0, 3] += c["shift"]
        state = dict(
            backend="simulation",
            connected=True,
            enabled=False,
            command_ready=False,
            mode=c["drag"] or ("moving" if c["motion"] else "idle"),
            errors=["fixture fault"] if c["fault"] else [],
            feedback_age=0.0,
            timestamp=time.time() - (1 if c["stale"] else 0),
            frames=dict(
                tool=tool,
                reference=dict(position=[1, 2, 3], orientation=[0, 0, 0, 1]),
                revision=c["revision"],
            ),
            joint_names=[f"j{i}" for i in range(6)],
            positions=None if c["missing_positions"] else [c["index"] * 0.01] * 6,
            velocities=[0.1 if c["motion"] else 0.0] * 6,
            efforts=[0.0] * 6,
            tcp_pose=None
            if c["missing_pose"]
            else dict(
                position=tcp[:3, 3].tolist(),
                orientation=Rotation.from_matrix(tcp[:3, :3]).as_quat().tolist(),
            ),
            control_lease=dict(active=c["lease"], owner="other" if c["lease"] else None),
            physical_teach=dict(active=c["drag"] == "physical_teach"),
            freedrive=dict(active=c["drag"] == "freedrive"),
            ros2_control=dict(armed=c["lease"], claimed=c["lease"]),
            target_tcp_pose=dict(position=[9, 8, 7], orientation=[0, 0, 0, 1]),
            target_positions=[9.0] * 6,
        )
        publisher.publish(String(data=json.dumps(state)))

    timer = probe.create_timer(0.025, publish)
    log = (tmp_path / "node.log").open("w")
    process = subprocess.Popen(
        [
            sys.executable,
            "-m",
            "robot_calibration_ros.tcp_calibration.node",
            "--ros-args",
            "-r",
            f"__ns:=/{station}",
            "-p",
            f"station_id:={station}",
            "-p",
            "mode:=sim",
            "-p",
            f"data_dir:={tmp_path}/data",
            "-p",
            f"dashboard_port:={port}",
        ],
        stdout=log,
        stderr=subprocess.STDOUT,
        env={
            **os.environ,
            "PYTHONPATH": str(tmp_path) + os.pathsep + os.environ.get("PYTHONPATH", ""),
        },
    )
    selected = None

    def get(path="state"):
        return json.load(urllib.request.urlopen(base + "/api/tcp/" + path, timeout=5))

    def post(action, payload=None, request_id=None):
        body = dict(
            request_id=request_id or uuid.uuid4().hex, session_id=selected, **(payload or {})
        )
        return json.load(
            urllib.request.urlopen(
                urllib.request.Request(
                    base + "/api/tcp/" + action,
                    json.dumps(body).encode(),
                    {"Content-Type": "application/json", "Origin": base},
                ),
                timeout=8,
            )
        )

    def change(**values):
        with lock:
            current.update(values)
        time.sleep(0.15)

    try:
        wait(lambda: len(get()["robots"]) == 1)
        assert not commands
        with sync_playwright() as pw:
            browser = pw.chromium.launch(headless=True, args=["--no-sandbox"])
            try:
                page = browser.new_page(viewport={"width": 1440, "height": 1000})
                errors = []
                page.on("pageerror", lambda error: errors.append(str(error)))
                page.goto(base)
                expect(page.locator("h1")).to_contain_text("固定针尖 TCP")
                expect(page.locator("#limit")).to_have_count(0)
                page.select_option("#robot", "robot")
                page.click("#connect")
                expect(page.locator("#feedback")).to_contain_text("实测 TCP")
                if declared_info:
                    page.wait_for_function("window.tcpSceneState?.modelVisible === true")
                    assert page.locator("#tcp-canvas").bounding_box()["height"] >= 360
                    initial = page.evaluate("window.tcpSceneState")
                    change(index=7)
                    page.wait_for_function("window.tcpSceneState?.joints[0] === 0.07")
                    assert page.evaluate("window.tcpSceneState.current") != initial["current"]
                    for endpoint in (
                        "/calibration-assets/vendor/%2e%2e/%2e%2e/__init__.py",
                        "/calibration-assets/robot/robot/%2e%2e/%2e%2e/__init__.py",
                        "/calibration-assets/robot/missing/model.urdf",
                    ):
                        assert page.request.get(base + endpoint).status != 200
                page.check("#setup-confirm")
                page.fill("#name", "TCP synthetic test")
                page.click("#create")
                expect(page.locator("#session")).to_contain_text("TCP synthetic test")
                selected = get()["selected"]["id"]
                if declared_info:
                    page.select_option("#camera", "camera")
                    page.click("#camera-connect")
                    expect(page.locator("#preview")).to_be_visible()
                for i in range(6):
                    change(
                        index=i,
                        motion=True,
                        lease=True,
                        drag="physical_teach" if i % 2 else "freedrive",
                    )
                    page.check("#aligned")
                    page.click("#capture-fit")
                    expect(page.locator("#count")).to_contain_text(f"{i + 1} 拟合")
                page.click("#solve")
                expect(page.locator("#result")).to_contain_text("32.000, -15.000, 173.000")
                for i in range(3):
                    change(index=20 + i, shift=0.005)
                    page.check("#aligned")
                    page.click("#capture-validation")
                    expect(page.locator("#count")).to_contain_text(f"{i + 1} 当前解验证")
                page.click("#validate")
                expect(page.locator("#result")).to_contain_text(
                    "独立验证误差：RMS 5.000 mm，最大 5.000 mm"
                )
                expect(page.locator("#result")).to_contain_text("由你根据使用要求判断")
                expect(page.locator("#result")).not_to_contain_text("通过")
                if declared_info:
                    page.wait_for_function("window.tcpSceneState?.samples === 9")
                    scene = page.evaluate("window.tcpSceneState")
                    np.testing.assert_allclose(
                        scene["candidate"], reference + [0.005, 0, 0], atol=1e-10
                    )
                    np.testing.assert_allclose(scene["reference"], reference, atol=1e-10)
                    page.click("#focus-tcp")
                    page.click("#reset-view")
                    change(paused=True)
                    page.wait_for_function("window.tcpSceneState?.fresh === false")
                    assert page.evaluate("window.tcpSceneState.current") is None
                    assert not page.evaluate("window.tcpSceneState.modelVisible")
                    change(paused=False)
                    page.wait_for_function("window.tcpSceneState?.modelVisible === true")
                with page.expect_download() as downloaded:
                    page.click("#export")
                data = json.load(open(downloaded.value.path()))
                assert "passed" not in data["session"]["validation"]
                assert "fit_passed" not in data["solution"]
                assert "max_error_m" not in data["session"]
                for sample in data["session"]["samples"]:
                    assert sample["capture_policy"] == "latest_measured_pose"
                    assert sample["after"]["velocities"] == [0.1] * 6
                    assert sample["after"]["control_lease"]["active"]
                    assert sample["after"]["tcp_pose"] != sample["after"]["target_tcp_pose"]
                assert not data["solution"]["orientation_calibrated"]
                assert not data["solution"]["controller_frame_installed"]
                if declared_info:
                    preview = data["session"]["samples"][0]["preview"]
                    raw = urllib.request.urlopen(
                        base + f"/tcp-records/{selected}/" + preview["image"]
                    ).read()
                    import hashlib

                    assert hashlib.sha256(raw).hexdigest() == preview["sha256"]
                else:
                    assert data["session"]["samples"][0]["preview"] is None
                page.screenshot(path=str(tmp_path / "tcp-browser.png"), full_page=True)
                assert not errors
            finally:
                browser.close()
        assert statuses and all(not s["motion_authorized"] for s in statuses)
        assert all(command == "info" for command in commands)
        assert commands  # Model metadata or missing base_frame uses read-only info.
        # Native ROS transaction transport and server/deadline guards.
        client = probe.create_client(CalibrationCommand, f"/{station}/tcp_calibration/command")
        assert client.wait_for_service(timeout_sec=5)
        request = CalibrationCommand.Request(
            schema_version=1, operation="state", request_id="ros_state", payload_json="{}"
        )
        future = client.call_async(request)
        wait(future.done)
        assert future.result().success
        request.operation = "capture"
        request.server_instance = "wrong"
        request.deadline_unix = time.time() + 10
        future = client.call_async(request)
        wait(future.done)
        assert not future.result().success
        for action in ("enable", "move", "apply"):
            with pytest.raises(urllib.error.HTTPError):
                post(action)
        count = len(get()["selected"]["samples"])
        with pytest.raises(urllib.error.HTTPError):
            post("capture", dict(alignment_confirmed=False))
        for mutation in (
            dict(revision=2),
            dict(paused=True),
            dict(stale=True),
            dict(fault=True),
            dict(missing_pose=True),
            dict(missing_positions=True),
        ):
            change(**mutation)
            time.sleep(0.25)
            with pytest.raises(urllib.error.HTTPError):
                post("capture", dict(alignment_confirmed=True))
            change(
                revision=1,
                paused=False,
                stale=False,
                fault=False,
                missing_pose=False,
                missing_positions=False,
            )
        assert len(get()["selected"]["samples"]) == count
        # Persistent selection after a fresh read-only connection.
        post("select", dict(id=selected, setup_confirmed=True))
        assert get()["solution"]["id"] == data["solution"]["id"]
        # Single-axis data is retained but rejected, even with exact contact geometry.
        change(scara=True)
        selected = post(
            "create",
            dict(robot_id="robot", setup_id="scara_fixture", tool_id="tip", setup_confirmed=True),
        )["id"]
        for i in range(4):
            change(index=i)
            post("capture", dict(alignment_confirmed=True))
        with pytest.raises(urllib.error.HTTPError) as rejected:
            post("solve")
        assert "SCARA" in rejected.value.read().decode()
        assert len(get()["selected"]["samples"]) == 4 and get()["solution"] is None
        assert all(command == "info" for command in commands)
    finally:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
            raise
        log.close()
        probe.destroy_timer(timer)
        probe.destroy_service(service)
        announce.close()
        camera.close()
        executor.shutdown(timeout_sec=3)
        thread.join(timeout=3)
        probe.destroy_node()
        rclpy.shutdown()
        assert process.returncode == 0, (tmp_path / "node.log").read_text()
