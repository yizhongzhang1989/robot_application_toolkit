"""Actual DDS/HTTP/browser with a four-axis synthetic robot. No hardware commands."""

import hashlib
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

import pytest

if os.getenv("ROBOT_TEST_ROS") != "1":
    pytest.skip("Set ROBOT_TEST_ROS=1 in an isolated DDS domain", allow_module_level=True)

import cv2
import numpy as np
import rclpy
from industry_cv_interfaces.srv import CalibrationCommand
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from robot_application_interfaces.srv import Control
from robot_runtime_common.devices import topic_endpoint
from robot_runtime_common.ros_devices import DeviceAnnouncer
from sensor_msgs.msg import Image
from std_msgs.msg import String


def wait(check, timeout=15):
    until = time.monotonic() + timeout
    while time.monotonic() < until:
        try:
            result = check()
            if result:
                return result
        except (OSError, ValueError, KeyError):
            pass
        time.sleep(0.05)
    raise AssertionError("condition timed out")


@pytest.mark.parametrize("declared_info", [True, False])
@pytest.mark.parametrize("profile", ["standard", "workflow"])
def test_planar_node_capture_solve_validate_project_and_browser(tmp_path, declared_info, profile):
    assert os.getenv("ROS_LOCALHOST_ONLY") == "1"
    assert int(os.environ["ROS_DOMAIN_ID"]) not in (0, 42)
    station = "plane_test_" + uuid.uuid4().hex[:8]
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    base = f"http://127.0.0.1:{port}"
    rclpy.init()
    probe = rclpy.create_node(station)
    executor = SingleThreadedExecutor()
    executor.add_node(probe)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    announced = []
    cameras = {}
    commands = []
    statuses = []
    current = {"pixel": [80, 60]}
    lock = threading.Lock()
    frames = dict(
        tool=dict(position=[0, 0, 0.1], orientation=[0, 0, 0, 1]),
        reference=dict(position=[0, 0, 0], orientation=[0, 0, 0, 1]),
        revision=1,
    )
    for identity in ("top", "second"):
        prefix = f"/{station}/{identity}"
        cameras[identity] = (
            probe.create_publisher(Image, prefix + "/image", qos_profile_sensor_data),
            probe.create_publisher(String, prefix + "/health", 1),
        )
        announced.append(
            DeviceAnnouncer(
                probe,
                dict(
                    station_id=station,
                    id=identity,
                    kind="camera",
                    mode="sim",
                    topics=dict(
                        image=topic_endpoint(prefix + "/image", "sensor_msgs/msg/Image"),
                        health=topic_endpoint(
                            prefix + "/health", "std_msgs/msg/String", qos="reliable"
                        ),
                    ),
                ),
            )
        )
    robot_topic = f"/{station}/scara/state"
    control_topic = f"/{station}/scara/control"
    robot = probe.create_publisher(String, robot_topic, 1)

    def control(request, response):
        if request.operation != "info":
            commands.append(request)
            return response
        assert not declared_info and not request.control_token
        response.request_id = request.request_id
        response.server_instance = "readonly_info_fixture"
        response.success = True
        response.result_json = json.dumps(dict(base_frame="base"))
        return response

    service = probe.create_service(Control, control_topic, control)
    announced.append(
        DeviceAnnouncer(
            probe,
            dict(
                station_id=station,
                id="scara",
                kind="robot",
                mode="sim",
                topics=dict(
                    state=topic_endpoint(robot_topic, "std_msgs/msg/String", qos="reliable")
                ),
                services=dict(
                    control=dict(
                        name=control_topic, type="robot_application_interfaces/srv/Control"
                    )
                ),
                information=dict(base_frame="base", joint_names=["r1", "r2", "z", "r4"])
                if declared_info
                else {},
            ),
        )
    )
    probe.create_subscription(
        String,
        f"/{station}/plane_calibration/status",
        lambda msg: statuses.append(json.loads(msg.data)),
        1,
    )

    def publish():
        with lock:
            pixel = list(current["pixel"])
        for identity, (image_pub, health_pub) in cameras.items():
            pixels = np.full(
                (480, 640, 3), (35, 50, 70) if identity == "top" else (140, 40, 20), np.uint8
            )
            for x in range(80, 640, 80):
                cv2.line(pixels, (x, 0), (x, 479), (95, 110, 125), 1)
            for y in range(60, 480, 60):
                cv2.line(pixels, (0, y), (639, y), (95, 110, 125), 1)
            cv2.circle(pixels, tuple(pixel), 7, (50, 235, 200), -1)
            if current.get("occluded"):
                pixels[:] = 0
            msg = Image()
            msg.header.stamp = probe.get_clock().now().to_msg()
            msg.height = 480
            msg.width = 640
            msg.step = 640 * 3
            msg.encoding = "bgr8"
            msg.data = array("B", pixels.tobytes())
            image_pub.publish(msg)
            health_pub.publish(String(data=json.dumps(dict(mode="sim", ready=True))))
        state = dict(
            backend="simulation",
            connected=True,
            enabled=False,
            command_ready=False,
            mode="idle",
            errors=[],
            feedback_age=0.0,
            timestamp=time.time(),
            frames=frames,
            joint_names=["r1", "r2", "z", "r4"],
            positions=[0.0, 0.0, 0.03, 0.0],
            velocities=[0.0, 0.0, 0.0, 0.0],
            efforts=[0.0, 0.0, 0.0, 0.0],
            tcp_pose=dict(
                position=[0.1 + pixel[0] * 0.0002, 0.2 + pixel[1] * 0.0002, 0.03],
                orientation=[0.0, 0.0, 0.0, 1.0],
            ),
            control_lease=dict(active=False, owner=None),
        )
        robot.publish(String(data=json.dumps(state)))

    timer = probe.create_timer(0.025, publish)
    log = (tmp_path / "node.log").open("w")
    process = subprocess.Popen(
        [
            sys.executable,
            "-m",
            "robot_calibration_ros.plane_calibration.node",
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
    )
    selected = None

    def get(path="/api/plane/state"):
        return json.load(urllib.request.urlopen(base + path, timeout=5))

    def post(action, payload=None, request_id=None):
        body = dict(
            request_id=request_id or uuid.uuid4().hex, session_id=selected, **(payload or {})
        )
        request = urllib.request.Request(
            base + "/api/plane/" + action,
            json.dumps(body).encode(),
            {"Content-Type": "application/json", "Origin": base},
        )
        return json.load(urllib.request.urlopen(request, timeout=8))

    def move(pixel):
        with lock:
            current["pixel"] = pixel
        wait(
            lambda: get()["robot_state"]
            and np.allclose(
                get()["robot_state"]["tcp_pose"]["position"][:2],
                [0.1 + pixel[0] * 0.0002, 0.2 + pixel[1] * 0.0002],
            )
        )
        time.sleep(0.1)

    try:
        wait(lambda: len(get()["cameras"]) == 2 and len(get()["robots"]) == 1)
        assert not commands
        post("connect", dict(camera_id="top", robot_id="scara"))
        wait(lambda: get()["robot_state"])
        value = post(
            "create",
            dict(
                camera_id="top",
                robot_id="scara",
                setup_id="fixture",
                fixed_camera_confirmed=True,
                max_error_m=0.001,
                validation_profile=profile,
            ),
        )
        selected = value["id"]
        assert value["plane_z_m"] == 0.03
        assert value["validation_profile"] == profile
        assert value["height_tolerance_m"] == (0.005 if profile == "workflow" else 0.001)
        for i, pixel in enumerate(([80, 60], [560, 60], [560, 420], [80, 420])):
            move(pixel)
            snapshot = post("snapshot")
            assert snapshot["image_size"] == [640, 480]
            raw = urllib.request.urlopen(base + snapshot["image_raw_url"], timeout=5).read()
            assert cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR).shape == (
                480,
                640,
                3,
            )
            if i == 0:
                move([200, 200])  # Later feedback must never replace the frozen pose.
            payload = dict(snapshot_id=snapshot["id"], pixel=pixel, role="fit")
            request_id = uuid.uuid4().hex
            sample = post("capture", payload, request_id)
            assert sample["image_sha256"] == hashlib.sha256(raw).hexdigest()
            assert post("capture", payload, request_id)["id"] == sample["id"]
            np.testing.assert_allclose(
                sample["xy_m"], [0.1 + pixel[0] * 0.0002, 0.2 + pixel[1] * 0.0002]
            )
        result = post("solve")
        assert result["fit_max_error_m"] < 1e-6
        with pytest.raises(urllib.error.HTTPError):
            post("activate")
        point = post("project", dict(pixel=[320, 240], preview=True))
        np.testing.assert_allclose(point["position_m"], [0.164, 0.248, 0.03], atol=1e-7)
        assert not point["active"] and not point["motion_authorized"]
        assert point["validation_profile"] == profile
        move([320, 240])
        snapshot = post("snapshot")
        post("capture", dict(snapshot_id=snapshot["id"], pixel=[320, 240], role="validation"))
        assert post("validate")["passed"]
        assert post("activate")["active"]
        assert post("project", dict(pixel=[320, 240]))["active"]
        client = probe.create_client(CalibrationCommand, f"/{station}/plane_calibration/command")
        assert client.wait_for_service(timeout_sec=5)
        request = CalibrationCommand.Request()
        request.schema_version = 1
        request.operation = "state"
        future = client.call_async(request)
        wait(future.done)
        response = future.result()
        assert response.success
        request.server_instance = response.server_instance
        request.operation = "project"
        request.request_id = uuid.uuid4().hex
        request.deadline_unix = time.time() + 20
        request.payload_json = json.dumps(dict(session_id=selected, pixel=[320, 240]))
        future = client.call_async(request)
        wait(future.done)
        assert future.result().success
        assert json.loads(future.result().result_json)["position_m"][2] == 0.03
        request.request_id = uuid.uuid4().hex
        request.server_instance = "wrong"
        future = client.call_async(request)
        wait(future.done)
        assert not future.result().success
        if os.getenv("ROBOT_TEST_BROWSER") == "1":
            from playwright.sync_api import expect, sync_playwright

            with sync_playwright() as playwright:
                browser = playwright.chromium.launch(headless=True, args=["--no-sandbox"])
                page = browser.new_page(viewport={"width": 1440, "height": 1100})
                errors = []
                page.on("pageerror", lambda e: errors.append(str(e)))
                page.goto(base, wait_until="domcontentloaded")
                page.wait_for_function("window.planeCalibrationState?.active")
                expect(page.locator("#mode")).to_contain_text("隔离仿真")
                if profile == "workflow":
                    expect(page.locator("#report")).to_contain_text("不代表精度验收")
                page.locator("#new-session").evaluate("e=>e.open=true")
                page.select_option("#validation-profile", "workflow")
                expect(page.locator("#tolerance")).to_have_value("10")
                page.select_option("#validation-profile", "standard")
                expect(page.locator("#tolerance")).to_have_value("1")
                page.locator("#new-session").evaluate("e=>e.open=false")
                expect(page.locator("#capture")).to_be_disabled()
                move([350, 270])
                page.click("#freeze")
                expect(page.locator("#image-status")).to_contain_text("冻结图像")
                box = page.locator("#image").bounding_box()
                page.mouse.click(
                    box["x"] + 350 / 640 * box["width"], box["y"] + 270 / 480 * box["height"]
                )
                # Chromium quantizes physical mouse coordinates to CSS pixels.
                clicked = [
                    float(x)
                    for x in page.locator("#pixel").inner_text().split("：")[1].split(" / ")
                ]
                np.testing.assert_allclose(clicked, [350, 270], atol=640 / box["width"])
                page.select_option("#role", "validation")
                page.click("#capture")
                expect(page.locator("#counts")).to_contain_text("2 个当前解的验证点")
                page.click("#validate")
                expect(page.locator("#report")).to_contain_text("新位置验证 通过")
                page.click("#activate")
                expect(page.locator("#report")).to_contain_text("已启用坐标转换")
                page.select_option("#click-mode", "project")
                # Capture clears the bitmap; a successful solve does not imply
                # that a new live frame has been decoded and is clickable yet.
                expect(page.locator("#empty")).to_be_hidden()
                page.locator("#image").scroll_into_view_if_needed()
                box = page.locator("#image").bounding_box()
                page.mouse.click(
                    box["x"] + 320 / 640 * box["width"], box["y"] + 240 / 480 * box["height"]
                )
                expect(page.locator("#projection")).to_contain_text("XYZ / mm：")
                xyz = [
                    float(x)
                    for x in page.locator("#projection")
                    .inner_text()
                    .split("XYZ / mm：")[1]
                    .splitlines()[0]
                    .split(" / ")
                ]
                np.testing.assert_allclose(xyz, [164, 248, 30], atol=0.2 * 640 / box["width"])
                page.screenshot(path=str(tmp_path / "plane-browser.png"), full_page=True)
                page.select_option("#camera", "second")
                page.click("#connect")
                page.wait_for_function("window.planeCalibrationState?.camera==='second'")
                expect(page.locator("#session-status")).to_contain_text("尚未选择")
                page.select_option("#sessions", selected)
                page.click("#open")
                expect(page.locator("#notice")).to_contain_text("会话已打开。")
                page.wait_for_function("window.planeCalibrationState?.active")
                page.locator("#new-session").evaluate("e=>e.open=true")
                page.select_option("#correspondence-mode", "fixed_points")
                page.select_option("#validation-profile", profile)
                page.check("#fixed")
                page.click("#create")
                expect(page.locator("#notice")).to_contain_text("会话已创建")
                selected = get()["selected"]["id"]
                assert not get()["selected"]["pose_initialized"]
                page.click("#take-reference")
                expect(page.locator("#image-status")).to_contain_text("待保存底图")
                page.select_option("#click-mode", "capture")
                fixed_pixels = [[80, 60], [560, 60], [560, 420], [80, 420], [320, 240], [360, 280]]
                page.locator("#image").scroll_into_view_if_needed()
                for pixel in fixed_pixels:
                    box = page.locator("#image").bounding_box()
                    page.mouse.click(
                        box["x"] + pixel[0] / 640 * box["width"],
                        box["y"] + pixel[1] / 480 * box["height"],
                    )
                expect(page.locator("#reference-status")).to_contain_text("待保存 6 个固定点")
                page.check("#reference-fixed")
                page.click("#save-reference")
                expect(page.locator("#image-status")).to_contain_text("固定点底图")
                reference = get()["selected"]["reference"]
                with lock:
                    current["occluded"] = True  # Tool occludes targets in every new capture.
                page.select_option("#role", "fit")
                for count, index in enumerate([0, 1, 2, 3, 0], 1):
                    move(fixed_pixels[index])
                    page.select_option("#anchor", f"point_{index + 1}")
                    expect(page.locator("#capture-anchor")).to_be_enabled()
                    page.click("#capture-anchor")
                    expect(page.locator("#counts")).to_contain_text(f"{count} 个拟合点")
                page.click("#solve")
                expect(page.locator("#notice")).to_contain_text("平面映射已求解")
                assert get()["solution"]["unique_fit_points"] == 4
                for count, index in enumerate([4, 5], 1):
                    move(fixed_pixels[index])
                    page.select_option("#anchor", f"point_{index + 1}")
                    expect(page.locator("#capture-anchor")).to_be_enabled()
                    page.click("#capture-anchor")
                    expect(page.locator("#counts")).to_contain_text(f"{count} 个当前解的验证点")
                page.click("#validate")
                expect(page.locator("#report")).to_contain_text("新位置验证 通过")
                page.click("#activate")
                expect(page.locator("#report")).to_contain_text("已启用坐标转换")
                saved = get()["selected"]
                assert (
                    saved["pose_initialized"]
                    and saved["samples"][0]["pixel"] == reference["anchors"][0]["pixel"]
                )
                assert saved["samples"][0]["reference_id"] == reference["id"]
                assert saved["samples"][0]["image_sha256"] != reference["image_sha256"]
                page.screenshot(path=str(tmp_path / "fixed-points-browser.png"), full_page=True)
                # External observers are caller evidence, not a node contact verdict.
                move(fixed_pixels[0])
                snapshot = post("snapshot")
                sample = post(
                    "capture",
                    dict(
                        snapshot_id=snapshot["id"],
                        anchor_id="point_1",
                        role="fit",
                        alignment_confirmed=True,
                        reference_unchanged_confirmed=True,
                        alignment_source="external_visual_confirmation",
                        alignment_evidence=dict(
                            method="Synthetic two-camera observer evidence",
                            artifact_sha256="a" * 64,
                            observer_camera_ids=["top", "second"],
                        ),
                    ),
                )
                assert sample["alignment_source"] == "external_visual_confirmation"
                assert sample["alignment_evidence"]["verified_by_node"] is False
                assert sample["pixel"] == reference["anchors"][0]["pixel"]
                assert get()["selected"]["active_solution"] is None
                assert not errors
                browser.close()
        assert statuses and not commands
        assert not any(s["motion_authorized"] for s in statuses)
        with pytest.raises(urllib.error.HTTPError):
            post("move", {})
        assert not commands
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
        for a in announced:
            a.close()
        probe.destroy_service(service)
        executor.shutdown(timeout_sec=3)
        thread.join(timeout=3)
        probe.destroy_node()
        rclpy.shutdown()
        assert process.returncode == 0, (tmp_path / "node.log").read_text()
