"""Standalone node, real DDS/HTTP/browser and toolkit; rendered optical fixtures only."""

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
from pathlib import Path

import pytest

if os.getenv("ROBOT_TEST_ROS") != "1":
    pytest.skip("Set ROBOT_TEST_ROS=1 in an isolated DDS domain", allow_module_level=True)

import cv2
import numpy as np
import rclpy
from industry_cv_interfaces.srv import CalibrationCommand
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from robot_calibration import CameraCalibration
from robot_runtime_common.devices import topic_endpoint
from robot_runtime_common.ros_devices import DeviceAnnouncer
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import Trigger

TOOLKIT = Path(__file__).resolve().parents[3] / "third_party/camera_calibration_toolkit"
PATTERN = {
    "pattern_id": "standard_chessboard",
    "parameters": {"width": 8, "height": 6, "square_size": 0.02},
}


def views():
    workflow = CameraCalibration(TOOLKIT, PATTERN)
    texture = workflow.pattern.generate_pattern_image(pixel_per_square=100)
    h, w = texture.shape[:2]
    pixels = np.float32([[0, 0], [w - 1, 0], [w - 1, h - 1], [0, h - 1]])
    corners = np.float32([[-0.02, -0.02, 0], [0.16, -0.02, 0], [0.16, 0.12, 0], [-0.02, 0.12, 0]])
    matrix = np.array([[900.0, 0, 480], [0, 910.0, 360], [0, 0, 1]])
    mount, board = np.eye(4), np.eye(4)
    mount[:3, :3] = Rotation.from_rotvec([0.08, -0.06, 0.12]).as_matrix()
    mount[:3, 3], board[:3, 3] = [0.03, -0.02, 0.06], [0.4, 0, 0.2]
    random = np.random.default_rng(42)
    for _ in range(36):
        rotation = random.uniform(-0.35, 0.35, 3)
        translation = [
            -0.07 + random.uniform(-0.03, 0.03),
            -0.05 + random.uniform(-0.03, 0.03),
            0.5 + random.uniform(-0.06, 0.08),
        ]
        projected = cv2.projectPoints(corners, rotation, np.array(translation), matrix, None)[
            0
        ].reshape(-1, 2)
        warp = cv2.getPerspectiveTransform(pixels, projected.astype(np.float32))
        image = cv2.warpPerspective(texture, warp, (960, 720), borderValue=(230, 230, 230))
        pose = np.eye(4)
        pose[:3, :3], pose[:3, 3] = Rotation.from_rotvec(rotation).as_matrix(), translation
        tcp = board @ np.linalg.inv(pose) @ np.linalg.inv(mount)
        yield (
            image,
            {
                "position": tcp[:3, 3].tolist(),
                "orientation": Rotation.from_matrix(tcp[:3, :3]).as_quat().tolist(),
            },
            mount,
        )


@pytest.mark.parametrize("mode", ["intrinsic", "eye_in_hand"])
def test_standalone_calibration_node(mode, tmp_path):
    assert os.getenv("ROS_LOCALHOST_ONLY") == "1"
    assert int(os.getenv("ROS_DOMAIN_ID", "0")) not in (0, 42)
    station = "calibration_test_" + uuid.uuid4().hex[:8]
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    rclpy.init()
    probe = rclpy.create_node(station)
    executor = SingleThreadedExecutor()
    executor.add_node(probe)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    announcements, publishers = [], {}
    lock = threading.Lock()
    sequence = list(views())
    current = [sequence[0]]
    status_messages = []
    probe.create_subscription(
        String,
        "/" + station + "/camera_calibration/status",
        lambda msg: status_messages.append(json.loads(msg.data)),
        1,
    )

    def camera(identity):
        prefix = "/" + station + "/" + identity
        publishers[identity] = (
            probe.create_publisher(Image, prefix + "/image_raw", qos_profile_sensor_data),
            probe.create_publisher(String, prefix + "/health", 1),
        )
        announcement = DeviceAnnouncer(
            probe,
            dict(
                station_id=station,
                id=identity,
                kind="camera",
                mode="sim",
                topics={
                    "image": topic_endpoint(prefix + "/image_raw", "sensor_msgs/msg/Image"),
                    "health": topic_endpoint(
                        prefix + "/health", "std_msgs/msg/String", qos="reliable"
                    ),
                },
            ),
        )
        announcements.append(announcement)
        return announcement

    camera("first_camera")
    robot_publisher = None
    if mode == "eye_in_hand":
        robot_publisher = probe.create_publisher(String, "/" + station + "/robot/state", 1)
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
                            "/" + station + "/robot/state", "std_msgs/msg/String", qos="reliable"
                        )
                    },
                    information={
                        "name": "Piper",
                        "joint_names": ["joint" + str(i) for i in range(1, 7)],
                        "capabilities": ["per_motion_joint_tolerance"],
                        "joint_limits": [dict(lower=-3.0, upper=3.0)] * 6,
                        "end_effector": "gripper",
                    },
                    presentation={"package": "piper_control", "dependency": "piper_control"},
                ),
            )
        )

    def publish():
        with lock:
            image, pose, _ = current[0]
        for identity, (raw, health) in list(publishers.items()):
            pixels = np.full_like(image, (10, 80, 180)) if identity == "late_camera" else image
            message = Image()
            message.header.stamp = probe.get_clock().now().to_msg()
            message.height, message.width = image.shape[:2]
            message.encoding, message.step, message.data = (
                "bgr8",
                image.shape[1] * 3,
                array("B", pixels.tobytes()),
            )
            raw.publish(message)
            health.publish(String(data=json.dumps(dict(mode="sim", ready=True))))
        if robot_publisher:
            robot_publisher.publish(
                String(
                    data=json.dumps(
                        dict(
                            backend="simulation",
                            connected=True,
                            enabled=False,
                            errors=[],
                            mode="idle",
                            feedback_age=0.0,
                            timestamp=time.time(),
                            velocities=[0.0] * 6,
                            positions=[0.0] * 6,
                            joint_names=["joint" + str(i) for i in range(1, 7)],
                            efforts=[0.0] * 6,
                            tcp_pose=pose,
                            frames={"revision": 1},
                            control_lease={"active": False, "owner": None},
                        )
                    )
                )
            )

    timer = probe.create_timer(0.05, publish)
    client = probe.create_client(CalibrationCommand, "/" + station + "/camera_calibration/command")
    log = (tmp_path / "node.log").open("w+")
    child = subprocess.Popen(
        [
            "ros2",
            "launch",
            "robot_calibration_ros",
            "calibration.launch.py",
            "station_id:=" + station,
            "namespace:=" + station,
            "toolkit_root:=" + str(TOOLKIT),
            "mode:=sim",
            "data_dir:=" + str(tmp_path / "records"),
            "dashboard_port:=" + str(port),
            "python:=" + sys.executable,
        ],
        stdout=log,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )
    base = "http://127.0.0.1:" + str(port)

    def wait(predicate, seconds=15):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            assert child.poll() is None, (tmp_path / "node.log").read_text()
            value = predicate()
            if value:
                return value
            time.sleep(0.05)
        raise AssertionError((tmp_path / "node.log").read_text())

    def command(operation, payload=None, *, expect=True, instance=None, request_id=None):
        request = CalibrationCommand.Request(
            schema_version=1,
            request_id=request_id or uuid.uuid4().hex,
            server_instance=instance
            or (status_messages[-1]["server_instance"] if status_messages else ""),
            operation=operation,
            payload_json=json.dumps(payload or {}),
            deadline_unix=time.time() + 10,
        )
        future = client.call_async(request)
        wait(future.done)
        response = future.result()
        assert response.success is expect, response.message
        return json.loads(response.result_json) if expect else response.message

    def state():
        with urllib.request.urlopen(base + "/api/calibration/state", timeout=3) as response:
            return json.load(response)

    try:
        assert client.wait_for_service(timeout_sec=15), (tmp_path / "node.log").read_text()
        wait(lambda: status_messages)
        wait(lambda: len(command("state")["cameras"]) == 1)
        camera("late_camera")
        wait(lambda: len(command("state")["cameras"]) == 2)

        def camera_live(identity):
            with urllib.request.urlopen(
                base + f"/api/calibration/cameras/{identity}/live"
            ) as response:
                return json.load(response)

        # A camera preview works before creating any calibration session, over actual DDS.
        wait(lambda: (camera_live("late_camera").get("image") or {}).get("fresh"))
        assert state()["selected"] is None
        with urllib.request.urlopen(
            base + "/api/calibration/cameras/late_camera/preview.jpg"
        ) as response:
            pixels = cv2.imdecode(np.frombuffer(response.read(), np.uint8), cv2.IMREAD_COLOR)
        np.testing.assert_allclose(pixels[0, 0], [10, 80, 180], atol=2)
        if mode == "eye_in_hand":
            wait(lambda: state()["robots"] and state()["robots"][0]["state"])
        else:
            assert state()["robots"] == []
        assert "instance" in command("create", expect=False, instance="old_instance")
        created = command(
            "create",
            dict(
                robot_id="arm" if robot_publisher else None,
                camera_id="first_camera",
                calibration_mode=mode,
                pattern=PATTERN,
                board_frame="test_board",
                setup_id="optical_fixture",
            ),
        )
        wait(lambda: state().get("board", {}).get("found") if state().get("board") else False)
        teaching_payload = dict(session_id=created["id"], robot_id="arm", camera_id="first_camera")
        if mode == "eye_in_hand":
            command("record_start", teaching_payload)
            for view in sequence[:5]:
                with lock:
                    current[0] = view
                wait(lambda: state()["robots"][0]["state"]["tcp_pose"] == view[1])
                time.sleep(0.12)
            recorded = command("record_stop", teaching_payload)
            assert recorded["recorded_count"] >= 4
            sampled = command("sample_teaching", {**teaching_payload, "count": 3})
            assert len(sampled["waypoints"]) == 3
            command("record_clear", teaching_payload)
        assert "differs" in command(
            "capture",
            {"split": "fit", "camera_id": "late_camera", "session_id": created["id"]},
            expect=False,
        )
        assert "differs" in command(
            "capture",
            {"split": "fit", "camera_id": "first_camera", "session_id": "old_session"},
            expect=False,
        )
        for index, view in enumerate(sequence):
            with lock:
                current[0] = view
            changed_at = time.time()

            def observed_view():
                observed = state()
                if (observed.get("board") or {}).get("timestamp", 0) <= changed_at:
                    return False
                if mode == "eye_in_hand":
                    feedback = observed["robots"][0]["state"]
                    return feedback and feedback["tcp_pose"] == view[1]
                return True

            # Confirm transport of this fixture, rather than assuming a sleep flushes DDS.
            wait(observed_view)
            if mode == "eye_in_hand":
                command("record_point", teaching_payload)
            request_id = uuid.uuid4().hex
            payload = {"split": "fit" if index < 30 else "validation"}
            job = command("capture", payload, request_id=request_id)
            assert command("capture", payload, request_id=request_id)["id"] == job["id"]
            terminal = wait(lambda: (s if (s := state())["job"]["status"] != "running" else None))
            assert terminal["job"]["status"] == "succeeded", terminal["job"]
        assert len(state()["selected"]["samples"]) == 36
        if mode == "eye_in_hand":
            teaching_plan = command("plan_teaching", teaching_payload)
            assert len(teaching_plan["waypoints"]) == 36
        command("solve")
        terminal = wait(lambda: (s if (s := state())["job"]["status"] != "running" else None), 90)
        assert terminal["job"]["status"] == "succeeded", terminal["job"]
        solution = terminal["solution"]
        assert solution["status"] == "computed" and solution["accepted"] is False
        assert len(solution["fit_ids"]) == len(solution["detected_fit_ids"]) == 36
        assert solution["validation_ids"] == solution["validation"] == []
        assert not solution["independent_validation"]
        assert list(solution["source_splits"].values()).count("validation") == 6
        if mode == "eye_in_hand":
            np.testing.assert_allclose(
                solution["handeye"]["cam2end_matrix"], sequence[0][2], atol=0.02
            )
        else:
            assert not solution.get("handeye")
            assert all(s["end_to_base"] is None for s in terminal["selected"]["samples"])
        for report in solution["reports"].values():
            url = (
                base
                + "/calibration-reports/"
                + created["id"]
                + "/"
                + solution["id"]
                + "/"
                + report["html"]
            )
            with urllib.request.urlopen(url) as response:
                assert response.status == 200 and b"<html" in response.read().lower()
        if os.getenv("ROBOT_TEST_BROWSER") == "1":
            from playwright.sync_api import sync_playwright

            with sync_playwright() as playwright:
                browser = playwright.chromium.launch(
                    headless=True,
                    args=[
                        "--use-gl=angle",
                        "--use-angle=swiftshader",
                        "--enable-unsafe-swiftshader",
                    ],
                )
                page = browser.new_page(viewport={"width": 1440, "height": 1100})
                errors = []
                page.on("pageerror", lambda error: errors.append(str(error)))
                page.goto(base)
                page.wait_for_function("window.calibrationConsoleState?.samples===36")
                page.wait_for_function("document.getElementById('board-image').naturalWidth>0")
                original = state()["selected"]["pattern"]
                page.click("#choose-pattern")
                page.select_option("#pattern-type-select", "grid_board")
                page.fill("#modal-param-marker_spacing", "0.0066")
                page.check("#modal-param-reverse_x")
                page.wait_for_function(
                    "document.querySelector('#pattern-preview-container img')?.naturalWidth > 0"
                )
                page.click("#apply-pattern")
                assert page.is_visible("#pattern")
                draft = json.loads(page.input_value("#pattern"))
                assert draft["pattern_id"] == "grid_board"
                assert draft["parameters"]["marker_spacing"] == 0.0066
                assert draft["parameters"]["reverse_x"] is True
                page.click("#choose-pattern")
                page.wait_for_function("!document.getElementById('apply-pattern').disabled")
                assert page.input_value("#modal-param-marker_spacing") == "0.0066"
                page.select_option("#pattern-type-select", "halcon_board")
                page.fill("#modal-param-diameter_ratio", "1.1")
                page.wait_for_function(
                    """() => {
                      const input=document.querySelector('#modal-param-diameter_ratio');
                      return !input.validity.valid && input.validationMessage &&
                        ['pattern-preview-container','pattern-info-display'].some(id=>{
                          const text=document.getElementById(id).textContent;
                          return text.includes(input.validationMessage)||text.includes('参数范围');
                        });
                    }"""
                )
                assert page.is_disabled("#apply-pattern")
                assert not page.locator("#pattern-preview-container img").count()
                page.fill("#modal-param-diameter_ratio", "0.5")
                page.wait_for_function("!document.getElementById('apply-pattern').disabled")
                page.keyboard.press("Escape")
                assert json.loads(page.input_value("#pattern")) == draft
                assert state()["selected"]["pattern"] == original
                if mode == "eye_in_hand":
                    try:
                        page.wait_for_function("window.calibrationSceneModels?.includes('arm')")
                        page.wait_for_function(
                            "window.calibrationSceneState?.robots.includes('arm')"
                        )
                        page.wait_for_function("window.calibrationTeachingScene?.waypoints===36")
                        assert page.locator("#teaching-points tr").count() == 36
                        reuse = page.evaluate("""async()=>{
                          const {CalibrationScene}=await import('/calibration-assets/web/calibration_scene.js');
                          const THREE=await import('three');
                          const data=await (await fetch('/api/calibration/state')).json();
                          const scene=Object.create(CalibrationScene.prototype);
                          Object.assign(scene,{teachingGroup:new THREE.Group(),teachingKey:'',teachingMarkers:new Map(),teachingBuilds:0});
                          const poses=new Map([[`robot/${data.teaching.robot_id}/base`,new THREE.Matrix4()]]);
                          const [first,second]=data.teaching.waypoints;
                          data.job={point_id:first.id};scene.updateTeaching(data,poses);
                          const marker=scene.teachingMarkers.get(first.id),texture=marker.label.material.map;
                          data.job.point_id=second.id;scene.updateTeaching(data,poses);
                          const result={builds:scene.teachingBuilds,
                            sameMarker:scene.teachingMarkers.get(first.id)===marker,
                            sameTexture:scene.teachingMarkers.get(first.id).label.material.map===texture,
                            restored:marker.marker.material.color.equals(new THREE.Color(marker.color)),
                            highlighted:scene.teachingMarkers.get(second.id).marker.material.color.equals(new THREE.Color('#ffe170'))};
                          scene.teachingGroup.traverse(o=>{o.geometry?.dispose();o.material?.map?.dispose();o.material?.dispose();});
                          return result;
                        }""")
                        assert reuse == dict(
                            builds=1,
                            sameMarker=True,
                            sameTexture=True,
                            restored=True,
                            highlighted=True,
                        )
                        page.wait_for_function("window.calibrationObservedBoard?.visible")
                        paired = page.evaluate("""async()=>{
                          const {CalibrationScene}=await import('/calibration-assets/web/calibration_scene.js');
                          const THREE=await import('three');
                          const data=await (await fetch('/api/calibration/state')).json();
                          const live=await (await fetch('/api/calibration/live')).json();
                          if(!live.scene_observation)throw Error('missing paired observation');
                          const observation=structuredClone(live.scene_observation);
                          observation.expires_unix=Date.now()/1000+5;
                          live.scene_observation=observation;
                          const scene=Object.create(CalibrationScene.prototype);
                          Object.assign(scene,{scene:new THREE.Scene(),models:new Map(),modelErrors:new Map(),
                            cameraGroup:new THREE.Group(),tcp:new THREE.AxesHelper(.08),status:()=>{},
                            load:()=>{},updateTeaching:()=>{}});
                          scene.update(data);scene.updateRealtime(data.robots,'arm',live);
                          const board=scene.extrinsics.get(observation.board.frame);
                          const initial=[...board.matrix.elements];
                          const tcpBefore=scene.poses.get('robot/arm/tcp').elements[12];
                          const moved=structuredClone(data.robots);moved[0].state.tcp_pose.position[0]+=.1;
                          scene.updateRealtime(moved,'arm',live);
                          const held=initial.every((v,i)=>Math.abs(v-board.matrix.elements[i])<1e-10);
                          const robotMoved=Math.abs(scene.poses.get('robot/arm/tcp').elements[12]-tcpBefore-.1)<1e-10;
                          scene.update(data); // An old full-state response cannot rewind the observation.
                          const afterSlow=initial.every((v,i)=>Math.abs(v-board.matrix.elements[i])<1e-10);
                          const newer=structuredClone(observation);newer.sequence++;
                          newer.edge.matrix[0][3]+=.02;live.scene_observation=newer;
                          scene.updateRealtime(moved,'arm',live);
                          const refreshed=Math.abs(board.matrix.elements[12]-initial[12]-.02)<1e-10;
                          scene.update(data);
                          const notRewound=Math.abs(board.matrix.elements[12]-initial[12]-.02)<1e-10;
                          newer.expires_unix=Date.now()/1000-1;scene.expireObservation();
                          const expired=!board.visible;
                          newer.expires_unix=Date.now()/1000+5;newer.session_id='another-session';
                          scene.updateRealtime(moved,'arm',live);
                          const rejected=!board.visible;
                          scene.scene.traverse(o=>{o.geometry?.dispose();o.material?.dispose();});
                          return {held,robotMoved,afterSlow,refreshed,notRewound,expired,rejected,
                            parent:observation.edge.parent,bracket:observation.robot_time_bracket.length};
                        }""")
                        assert paired == dict(
                            held=True,
                            robotMoved=True,
                            afterSlow=True,
                            refreshed=True,
                            notRewound=True,
                            expired=True,
                            rejected=True,
                            parent="robot/arm/base",
                            bracket=2,
                        )
                    except Exception:
                        page.screenshot(path=str(tmp_path / "scene-failure.png"), full_page=True)
                        (tmp_path / "scene-failure.json").write_text(
                            json.dumps(
                                {
                                    "state": state(),
                                    "errors": errors,
                                    "scene_status": page.locator("#scene-status").inner_text(),
                                }
                            )
                        )
                        raise
                page.wait_for_timeout(1000)  # let initial mesh/GPU upload finish before timing
                rates = page.evaluate("""async()=>{
                  const image=document.getElementById('board-image');let images=0;
                  const poses=new Set(),frames=new Set(),loaded=()=>images++;
                  image.addEventListener('load',loaded);
                  const timer=setInterval(()=>{
                    const live=window.calibrationLiveState;
                    if(live?.imageSequence)frames.add(live.imageSequence);
                    if(live?.robotTimestamps?.[0])poses.add(live.robotTimestamps[0]);
                  },10);
                  await new Promise(resolve=>setTimeout(resolve,2500));
                  clearInterval(timer);image.removeEventListener('load',loaded);
                  return {images,frames:frames.size,poses:poses.size};
                }""")
                assert rates["images"] >= 25 and rates["frames"] >= 25, rates
                if mode == "eye_in_hand":
                    assert rates["poses"] >= 25, rates
                page.select_option("#camera", "late_camera")
                page.wait_for_function(
                    "window.calibrationPreviewState.camera==='late_camera' && window.calibrationPreviewState.fresh"
                )
                pixel = page.locator("#board-image").evaluate("""image=>{
                  const canvas=document.createElement('canvas'),ctx=canvas.getContext('2d');
                  ctx.drawImage(image,0,0);return [...ctx.getImageData(0,0,1,1).data].slice(0,3);
                }""")
                np.testing.assert_allclose(pixel, [180, 80, 10], atol=2)
                assert page.locator("#capture").is_disabled()
                assert state()["selected"]["id"] == created["id"]
                assert len(state()["selected"]["samples"]) == 36
                page.select_option("#camera", "first_camera")
                page.wait_for_function(
                    "window.calibrationPreviewState.camera==='first_camera' && window.calibrationPreviewState.fresh"
                )
                page.screenshot(path=str(tmp_path / "dashboard.png"), full_page=True)
                page.click("#task-results > summary")
                links = page.locator("#reports a")
                assert links.count() == len(solution["reports"])
                for index in range(links.count()):
                    with page.expect_popup() as popup:
                        links.nth(index).click()
                    report_page = popup.value
                    report_page.wait_for_load_state()
                    assert report_page.locator("img[src]").count() > 0
                    assert report_page.locator("img[src]").evaluate_all(
                        "images=>images.every(i=>i.complete&&i.naturalWidth>0)"
                    )
                    report_page.close()
                assert not errors, errors
                browser.close()
        command("capture", {"split": "validation"})
        cancel_client = probe.create_client(Trigger, "/" + station + "/camera_calibration/cancel")
        assert cancel_client.wait_for_service(timeout_sec=2)
        cancelled = cancel_client.call_async(Trigger.Request())
        wait(cancelled.done)
        assert cancelled.result().success
        terminal = wait(lambda: (s if (s := state())["job"]["status"] != "running" else None))
        assert terminal["job"]["status"] == "cancelled"
        assert len(terminal["selected"]["samples"]) == 36
        announcements[0].close()
        wait(lambda: len(state()["cameras"]) == 1)
        command("capture", {"split": "validation"})
        terminal = wait(lambda: (s if (s := state())["job"]["status"] != "running" else None))
        assert terminal["job"]["status"] == "failed"
        assert "camera" in terminal["job"]["error"]
    finally:
        if child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
            child.wait(timeout=15)
        log.close()
        probe.destroy_timer(timer)
        for announcement in announcements:
            announcement.close()
        executor.shutdown(timeout_sec=3)
        thread.join(timeout=3)
        probe.destroy_node()
        rclpy.shutdown()
        assert child.returncode == 0, (tmp_path / "node.log").read_text()
        assert "process has died" not in (tmp_path / "node.log").read_text()
