"""Unknown native types and schema upgrades; real detection, synthetic images only."""

import copy
import json
import os
import threading
import time
import uuid
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from robot_calibration import CameraCalibration
from robot_calibration.pattern_contract import native_identity, planar_points
from robot_calibration_ros.calibration.web import CalibrationWeb
from robot_calibration_ros.tcp_verification.acquisition import plan_files
from robot_calibration_ros.tcp_verification.board import Board
from robot_calibration_ros.tcp_verification.geometry import cartesian_route
from robot_calibration_ros.tcp_verification.node import Rehearsal
from robot_calibration_ros.tcp_verification.recipe import DEFAULTS, Preview
from robot_calibration_ros.tcp_verification.session import Console

CONFIG = dict(pattern_id="isolated_coded_panel", parameters={})


def upgraded_schema(root):
    path = root / "core/calibration_patterns/dynamic_pattern.json"
    schema = json.loads(path.read_text())
    edge = next(f for f in schema["parameters"] if f["name"] == "edge")
    edge.update(default=0.03, min=0.02, max=0.05)
    schema["parameters"].append(
        dict(
            name="border",
            native_name="border_bits",
            type="integer",
            default=2,
            min=1,
            max=3,
            label="Border",
            description="Bits",
        )
    )
    schema["parameters"].append(
        dict(
            name="origin",
            type="integer",
            default=0,
            min=0,
            max=0,
            label="Origin",
            description="Zero value",
        )
    )
    path.write_text(json.dumps(schema))


def detected_board(root, config=CONFIG):
    workflow = CameraCalibration.validated_pattern(root, config)
    image = workflow.pattern.generate_pattern_image()
    h, w = image.shape[:2]
    mount = np.diag([1.0, -1.0, -1.0, 1.0])
    mount[:3, 3] = [0.25, 0.1, 0.25]
    bundle = dict(
        cameras=dict(
            camera=dict(
                intrinsics=dict(
                    image_size=[w, h],
                    camera_matrix=[[800, 0, w / 2], [0, 800, h / 2], [0, 0, 1]],
                    distortion_coefficients=[0.0] * 5,
                ),
                extrinsics=dict(
                    mount="base",
                    robot_id="robot",
                    board_frame="legacy",
                    camera_to_base=mount.tolist(),
                ),
            )
        ),
        boards=dict(
            legacy=dict(
                robot_id="robot",
                pattern=workflow.pattern_config,
                pattern_sha256=workflow.pattern_sha256,
            )
        ),
    )
    board = Board(root, bundle, "camera", "robot", pattern=config)
    frames = [
        SimpleNamespace(
            image=image.copy(), sequence=i, connection_id=1, received_at_unix=time.time()
        )
        for i in range(1, 4)
    ]
    view = board.freeze(frames)
    view.update(
        visit_speeds=DEFAULTS["speeds"],
        visit_accelerations=DEFAULTS["accelerations"],
        point_distance_mm=0,
        path_mode="straight",
    )
    return board, view, frames, bundle


def test_unknown_type_native_detection_route_provenance_and_legacy_records(
    dynamic_toolkit, tmp_path
):
    assert CONFIG["pattern_id"] in CameraCalibration.pattern_configurations(dynamic_toolkit)
    board, view, frames, bundle = detected_board(dynamic_toolkit)
    original = copy.deepcopy(bundle)
    identity = view["reference"]["observation"]["native_identity"]
    assert len(view["targets"]) == len(identity["point_keys"]) == 64
    assert identity["independent_physical_verification"] is False
    assert len(identity["ids"]) == 16
    assert view["pattern_source"]["provider"] == "camera_calibration_toolkit"
    assert "toolkit" not in view["pattern_source"]
    steps = cartesian_route(view, [0.25, 0.1, 0.20], [0, 0, 0, 1])
    assert sum(s["phase"] == "position" for s in steps) == 64
    plan = dict(board=view, steps=steps)
    plan_files(tmp_path, plan, frames)
    assert json.loads((tmp_path / "pattern.json").read_text()) == view["pattern"]
    board.verify_geometry(view)
    legacy = Board(dynamic_toolkit, bundle, "camera", "robot")
    assert legacy.selection == "camera_calibration"
    assert legacy.freeze(frames)["pattern_sha256"] == view["pattern_sha256"]
    assert bundle == original
    # The same model coordinate must retain its detector-supplied identity.
    changed = copy.deepcopy(view["reference"])
    changed["observation"]["native_identity"]["point_keys"][0][0] += 100
    with pytest.raises(ValueError, match="身份复核失败"):
        board.check(view["reference"], changed)
    upgraded_schema(dynamic_toolkit)
    with pytest.raises(ValueError, match="实现或参数定义已改变"):
        board.observe(frames[0].image)
    new = Board(dynamic_toolkit, bundle, "camera", "robot", pattern=CONFIG)
    with pytest.raises(ValueError, match="frozen geometry"):
        new.verify_geometry(view)
    assert bundle == original


def test_native_identity_cannot_be_replaced_by_ordered_geometry(dynamic_toolkit):
    config = dict(pattern_id="standard_chessboard", parameters={})
    model = CameraCalibration.validated_pattern(dynamic_toolkit, config)
    image = model.pattern.generate_pattern_image()
    assert model.observe(image)["found"]
    with pytest.raises(ValueError, match="原生特征编号"):
        model.observe(image, require_identity=True)
    pattern = CameraCalibration.validated_pattern(dynamic_toolkit, CONFIG).pattern
    objects = pattern.generate_object_points()
    for ids in (None, np.array([0, 0]), np.array([-1]), np.array([0.5])):
        with pytest.raises(ValueError, match="编号"):
            native_identity(pattern, ids, objects)
    with pytest.raises(ValueError, match="顺序不一致"):
        native_identity(pattern, np.array([1, 0]), objects[:8])
    pattern.is_planar = False
    with pytest.raises(ValueError, match="不是平面板"):
        planar_points(pattern)
    pattern.is_planar = True
    pattern.generate_object_points = lambda: np.zeros((20, 3))
    with pytest.raises(ValueError, match="二维点集"):
        planar_points(pattern)


def test_every_discovered_native_pattern_detects_and_builds_a_route(dynamic_toolkit):
    """No board table: run the exact native API for every discovered implementation."""
    definitions = CameraCalibration.pattern_configurations(dynamic_toolkit)
    assert "isolated_ordered_panel" in definitions
    for name in definitions:
        config = dict(pattern_id=name, parameters={})
        board, view, frames, _ = detected_board(dynamic_toolkit, config)
        found, pixels, ids = board.workflow.pattern.detect_corners(frames[0].image)
        assert found, name
        obs = view["reference"]["observation"]
        assert len(view["targets"]) == len(pixels.reshape(-1, 2)), name
        np.testing.assert_allclose(obs["image_points"], pixels.reshape(-1, 2), rtol=0, atol=0)
        np.testing.assert_allclose(
            obs["object_points_m"],
            board.workflow.pattern.generate_object_points(ids).reshape(-1, 3),
            rtol=0,
            atol=0,
        )
        identity = obs["native_identity"]
        assert identity["independent_physical_verification"] is False
        if ids is None:
            assert identity["kind"] == "native_order"
            assert identity["ids"] is None and identity["persistent_identity"] is False
            assert obs["corner_indices"] == list(range(len(board.objects)))
        else:
            assert identity["kind"] == "native_ids"
            assert identity["ids"] == ids.reshape(-1).tolist()
        steps = cartesian_route(view, [0.25, 0.1, 0.5], [0, 0, 0, 1])
        assert [s["index"] for s in steps if s["phase"] == "position"] == list(
            range(len(board.objects))
        )


def test_complete_small_native_board_is_not_rejected_by_old_large_board_gates(dynamic_toolkit):
    board, view, _, _ = detected_board(
        dynamic_toolkit,
        dict(
            pattern_id="standard_chessboard", parameters=dict(width=3, height=3, square_size=0.005)
        ),
    )
    assert len(view["targets"]) == 9
    board.verify_geometry(view)
    assert len(cartesian_route(view, [0.25, 0.1, 0.5], [0, 0, 0, 1])) > 9


def test_ordered_detection_requires_complete_data_and_consistent_pose(dynamic_toolkit, monkeypatch):
    board, view, frames, _ = detected_board(
        dynamic_toolkit, dict(pattern_id="isolated_ordered_panel", parameters={})
    )
    native = board.workflow.pattern.detect_corners

    def reversed_order(image):
        found, pixels, ids = native(image)
        return found, pixels[::-1].copy(), ids

    monkeypatch.setattr(board.workflow.pattern, "detect_corners", reversed_order)
    with pytest.raises(ValueError, match="Board moved"):
        board.check(view["reference"], board.observe(frames[0].image))

    def partial(image):
        found, pixels, ids = native(image)
        return found, pixels[:-1], ids

    monkeypatch.setattr(board.workflow.pattern, "detect_corners", partial)
    with pytest.raises(ValueError, match="对应关系无效"):
        board.observe(frames[0].image)
    with pytest.raises(ValueError, match="完整板"):
        native_identity(board.workflow.pattern, None, board.objects[:-1], allow_ordered=True)


def test_missing_detection_explains_native_failure_and_selected_board(dynamic_toolkit):
    board, _, frames, _ = detected_board(
        dynamic_toolkit, dict(pattern_id="standard_chessboard", parameters={})
    )
    with pytest.raises(ValueError, match="原生检测未检出 Standard Chessboard.*88 点"):
        board.observe(np.full_like(frames[0].image, 255))


def test_native_json_loader_owns_legacy_parameter_aliases(dynamic_toolkit):
    # These aliases belong to the native type; the adapter must not inject
    # conflicting current defaults or implement a HALCON migration itself.
    config = dict(
        pattern_id="halcon_board", parameters=dict(width=7, height=7, pitch=0.02, diameter=0.008)
    )
    native = CameraCalibration(dynamic_toolkit, config)
    accepted = CameraCalibration.validated_pattern(dynamic_toolkit, config)
    preview, png = CameraCalibration.preview_pattern(dynamic_toolkit, config)
    assert accepted.pattern_config == preview == native.pattern_config
    assert preview["parameters"]["spacing"] == 0.02
    assert preview["parameters"]["diameter_ratio"] == 0.4
    assert png.startswith(b"\x89PNG")


def test_schema_updates_defaults_ranges_and_native_serialization(dynamic_toolkit):
    before, png = CameraCalibration.preview_pattern(dynamic_toolkit, CONFIG)
    assert png.startswith(b"\x89PNG") and before["parameters"]["edge"] == 0.025
    upgraded_schema(dynamic_toolkit)
    after, png = CameraCalibration.preview_pattern(dynamic_toolkit, CONFIG)
    assert png.startswith(b"\x89PNG") and after["parameters"]["edge"] == 0.03
    assert after["parameters"]["border"] == 2
    for values in (dict(edge=0.015), dict(columns=2.5), dict(rows=True), dict(gap=float("nan"))):
        with pytest.raises(ValueError):
            CameraCalibration.validated_pattern(dynamic_toolkit, dict(CONFIG, parameters=values))


def test_loaded_code_cannot_claim_updated_disk_source(dynamic_toolkit):
    model = CameraCalibration.validated_pattern(dynamic_toolkit, CONFIG)
    original = model.pattern_source()
    path = dynamic_toolkit / "core/calibration_patterns/dynamic_pattern.py"
    path.write_text(path.read_text() + "\n# isolated upgrade\n")
    with pytest.raises(ValueError, match="已加载版本不一致"):
        model.pattern_source()
    assert original["core_sha256"]


def test_rehearsal_records_source_and_rejects_stale_schema(dynamic_toolkit):
    backend = Rehearsal(toolkit=dynamic_toolkit)
    config = dict(DEFAULTS, pattern=CONFIG)
    job = SimpleNamespace(check=lambda: None)
    preview = backend.preview(config, job)
    assert preview.plan["mode"] == "sim"
    assert preview.plan["board"]["pattern_sha256"]
    assert preview.plan["board"]["pattern_source"]["provider"] == "camera_calibration_toolkit"
    upgraded_schema(dynamic_toolkit)
    with pytest.raises(ValueError, match="已改变"):
        backend.execute(config, preview, job)


def test_new_session_uses_schema_and_keeps_legacy_record_immutable(dynamic_toolkit, tmp_path):
    from robot_calibration.sessions import CalibrationSessions

    sessions = CalibrationSessions(tmp_path / "sessions", dynamic_toolkit, "sim")
    args = dict(
        robot_id=None, camera_id="camera", pattern=CONFIG, calibration_mode="intrinsic", frames=None
    )
    record = sessions.create(**args)
    path = sessions.directory(record["id"]) / "session.json"
    before = path.read_bytes()
    assert record["pattern_source"]["provider"] == "camera_calibration_toolkit"
    upgraded_schema(dynamic_toolkit)
    assert sessions.read(record["id"])["pattern"] == record["pattern"]
    assert path.read_bytes() == before
    with pytest.raises(ValueError, match="edge"):
        sessions.create(**dict(args, pattern=dict(CONFIG, parameters=dict(edge=0.015))))
    new = sessions.create(**args)
    assert new["pattern"]["parameters"]["border"] == 2


def test_partial_frame_correspondence_and_conflict_outside_reference(dynamic_toolkit, monkeypatch):
    board, view, frames, _ = detected_board(dynamic_toolkit)
    reference = view["reference"]
    readings = []
    for rows in (range(60), range(4, 64), range(4, 64)):
        obs = copy.deepcopy(reference["observation"])
        for key in ("corner_indices", "object_points_m", "image_points"):
            obs[key] = [obs[key][i] for i in rows]
        obs["native_identity"]["point_keys"] = [
            obs["native_identity"]["point_keys"][i] for i in rows
        ]
        obs["count"] = len(rows)
        readings.append(dict(reference, observation=obs))
    assert board.check_visible(readings[0], readings[1]) < 0.0005
    iterator = iter(readings)
    monkeypatch.setattr(board, "observe", lambda _: next(iterator))
    assert len(board.freeze(frames)["targets"]) == 64
    readings[2]["observation"]["native_identity"]["point_keys"][-1][0] += 100
    iterator = iter(readings)
    with pytest.raises(ValueError, match="身份复核失败"):
        board.freeze(frames)


@pytest.mark.parametrize(
    "fault,reason", [("oversize", "2400"), ("memory", "allocate"), ("timeout", "6 秒")]
)
def test_native_preview_resources_are_bounded_without_type_specific_rules(
    dynamic_toolkit, fault, reason
):
    with pytest.raises(ValueError, match=reason):
        CameraCalibration.preview_pattern(
            dynamic_toolkit, dict(CONFIG, parameters=dict(fixture_fault=fault))
        )
    # A failed worker must release the shared renderer slot.
    assert CameraCalibration.preview_pattern(dynamic_toolkit, CONFIG)[1].startswith(b"\x89PNG")


class NativeDetectionRehearsal(Rehearsal):
    """Real native image detection and route generation, without any robot API."""

    def preview(self, data, job):
        board, view, frames, _ = detected_board(self.toolkit, data["pattern"])
        home = [0.25, 0.1, 0.20]
        view.update(
            visit_speeds=data["speeds"],
            visit_accelerations=data["accelerations"],
            point_distance_mm=data["point_distance_mm"],
            path_mode=data["path_mode"],
        )
        plan = dict(
            mode="sim",
            start_tcp_m=home,
            orientation=[0, 0, 0, 1],
            created_unix=time.time(),
            config=data,
            board=view,
            steps=cartesian_route(view, home, [0, 0, 0, 1]),
            blockers=[],
            calibration=dict(version="synthetic-image"),
        )
        plan_files(Path(self.temp.name), plan, frames)
        return Preview(plan, Path(self.temp.name), {})


@pytest.fixture
def center_web(dynamic_toolkit, tmp_path):
    root = os.getenv("ROBOT_TEST_STATION_ROOT")
    if os.getenv("ROBOT_TEST_ROS") != "1" or not root:
        pytest.skip("requires isolated DDS and explicit station root for deployed center adapter")
    assert os.environ["ROS_LOCALHOST_ONLY"] == "1"
    assert int(os.environ["ROS_DOMAIN_ID"]) not in (0, 42, 187)
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from station_runtime.calibration_center import CalibrationCenter

    context = Context()
    rclpy.init(context=context)
    node = rclpy.create_node("dynamic_board_" + uuid.uuid4().hex[:8], context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    root = Path(root)
    config = json.loads((root / "config/workstation.json").read_text())
    config["station_id"] = node.get_name()
    path = tmp_path / "workstation.json"
    path.write_text(json.dumps(config))
    center = CalibrationCenter(
        node=node,
        config_file=path,
        workspace=tmp_path,
        dependencies=root / "config/dependencies.json",
        mode="sim",
    )
    center.camera.toolkit = center.plane.toolkit = dynamic_toolkit
    center.start()
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    web = CalibrationWeb(
        center,
        "127.0.0.1",
        0,
        root_path="/center",
        api_prefix=("/api/calibration/", "/api/tcp/", "/api/plane/", "/api/center/"),
    )
    web.fixture_node = node
    web.fixture_station = config["station_id"]
    try:
        yield web
    finally:
        web.close()
        center.close()
        executor.shutdown()
        thread.join(3)
        node.destroy_node()
        context.try_shutdown()


def browser_picker(page, root, dynamic_toolkit, *, verification):
    from playwright.sync_api import expect

    errors = []
    page.on("pageerror", lambda error: errors.append(str(error)))
    page.goto(root)
    if not verification:
        page.locator("#task-session").evaluate("e=>e.open=true")
    page.click("#choose-pattern")
    page.select_option("#pattern-type-select", CONFIG["pattern_id"])
    expect(page.locator("#modal-param-edge")).to_have_value("0.025")
    expect(page.locator("#pattern-preview-container img")).to_be_visible()
    expect(page.locator("#apply-pattern")).to_be_enabled()
    page.click("#apply-pattern")
    chosen = json.loads(page.input_value("#pattern"))
    assert chosen["pattern_id"] == CONFIG["pattern_id"]
    assert chosen["parameters"]["edge"] == 0.025
    if verification:
        page.click("#preview")
        expect(page.locator("#points tr")).to_have_count(64)
        expect(page.locator("#confirmed")).to_be_enabled()
        assert page.request.get(root + "/pattern.json").json() == chosen
    upgraded_schema(dynamic_toolkit)
    # Select anew to use new defaults, rather than overwriting an existing board.
    page.click("#choose-pattern")
    page.select_option("#pattern-type-select", "standard_chessboard")
    page.select_option("#pattern-type-select", CONFIG["pattern_id"])
    expect(page.locator("#modal-param-edge")).to_have_value("0.03")
    expect(page.locator("#modal-param-edge")).to_have_attribute("min", "0.02")
    expect(page.locator("#modal-param-edge")).to_have_attribute("max", "0.05")
    expect(page.locator("#modal-param-border")).to_have_value("2")
    expect(page.locator("#modal-param-origin")).to_have_value("0")
    expect(page.locator("#modal-param-origin")).to_have_attribute("min", "0")
    expect(page.locator("#modal-param-origin")).to_have_attribute("max", "0")
    expect(page.locator("#pattern-preview-container img")).to_be_visible()
    expect(page.locator("#apply-pattern")).to_be_enabled()
    page.click("#apply-pattern")
    updated = json.loads(page.input_value("#pattern"))
    assert updated["parameters"]["border"] == 2
    assert updated["parameters"]["edge"] == 0.03
    if verification:
        expect(page.locator("#confirmed")).to_be_disabled()
        state = page.request.get(root + "/api/verify/state").json()
        config = dict(state["config"], pattern=updated)
        response = page.request.post(
            root + "/api/verify/execute", data=dict(config=config, sha=state["sha"], confirmed=True)
        )
        assert response.status == 409
        page.click("#preview")
        expect(page.locator("#confirmed")).to_be_enabled()
        assert page.request.get(root + "/pattern.json").json() == updated
    endpoint = "/api/verify/" if verification else "/api/calibration/"
    response = page.request.post(
        root + endpoint + "pattern_preview",
        data=dict(pattern=dict(CONFIG, parameters=dict(edge=0.015))),
    )
    assert response.status >= 400 and "edge" in response.text()
    assert not errors


@pytest.mark.skipif(os.getenv("ROBOT_TEST_BROWSER") != "1", reason="requires Chromium")
def test_unknown_pattern_actual_verification_browser(dynamic_toolkit):
    from playwright.sync_api import sync_playwright

    app = Console(NativeDetectionRehearsal(toolkit=dynamic_toolkit), "dynamic_board")
    web = CalibrationWeb(app, "127.0.0.1", 0, root_path="/verify", api_prefix="/api/verify/")
    try:
        with sync_playwright() as playwright:
            browser = playwright.chromium.launch()
            browser_picker(
                browser.new_page(),
                f"http://127.0.0.1:{web.server.server_port}",
                dynamic_toolkit,
                verification=True,
            )
            browser.close()
    finally:
        app.close()
        web.close()


@pytest.mark.skipif(os.getenv("ROBOT_TEST_BROWSER") != "1", reason="requires Chromium")
def test_unknown_pattern_actual_station_center_browser(center_web, dynamic_toolkit):
    from playwright.sync_api import sync_playwright

    with sync_playwright() as playwright:
        browser = playwright.chromium.launch()
        browser_picker(
            browser.new_page(),
            f"http://127.0.0.1:{center_web.server.server_port}",
            dynamic_toolkit,
            verification=False,
        )
        browser.close()


@pytest.mark.skipif(os.getenv("ROBOT_TEST_BROWSER") != "1", reason="requires Chromium")
def test_all_native_boards_in_verification_browser(dynamic_toolkit):
    from playwright.sync_api import expect, sync_playwright

    app = Console(NativeDetectionRehearsal(toolkit=dynamic_toolkit), "all_native_boards")
    web = CalibrationWeb(app, "127.0.0.1", 0, root_path="/verify", api_prefix="/api/verify/")
    try:
        with sync_playwright() as playwright:
            browser = playwright.chromium.launch()
            page = browser.new_page()
            errors = []
            page.on("pageerror", lambda error: errors.append(str(error)))
            page.goto(f"http://127.0.0.1:{web.server.server_port}")
            for name in CameraCalibration.pattern_configurations(dynamic_toolkit):
                page.click("#choose-pattern")
                page.select_option("#pattern-type-select", name)
                expect(page.locator("#apply-pattern")).to_be_enabled()
                expect(page.locator("#pattern-preview-container img")).to_be_visible()
                page.click("#apply-pattern")
                chosen = json.loads(page.input_value("#pattern"))
                assert chosen["pattern_id"] == name
                model = CameraCalibration(dynamic_toolkit, chosen)
                _, pixels, ids = model.pattern.detect_corners(
                    model.pattern.generate_pattern_image()
                )
                page.click("#preview")
                expect(page.locator("#confirmed")).to_be_enabled()
                expect(page.locator("#points tr")).to_have_count(len(pixels.reshape(-1, 2)))
                expect(page.locator("#quality")).to_contain_text(
                    "原生完整点序" if ids is None else "原生编码编号"
                )
            assert not errors
            browser.close()
    finally:
        app.close()
        web.close()


@pytest.mark.skipif(os.getenv("ROBOT_TEST_BROWSER") != "1", reason="requires Chromium")
def test_all_native_boards_in_center_browser_and_ros_detection(center_web, dynamic_toolkit):
    from array import array

    from playwright.sync_api import expect, sync_playwright
    from rclpy.qos import qos_profile_sensor_data
    from robot_runtime_common.devices import topic_endpoint
    from robot_runtime_common.ros_devices import DeviceAnnouncer
    from sensor_msgs.msg import Image
    from std_msgs.msg import String

    node, station = center_web.fixture_node, center_web.fixture_station
    topic = "/" + station + "/pattern_camera"
    raw = node.create_publisher(Image, topic + "/image", qos_profile_sensor_data)
    health = node.create_publisher(String, topic + "/health", 1)
    announcer = DeviceAnnouncer(
        node,
        dict(
            station_id=station,
            id="pattern_camera",
            kind="camera",
            mode="sim",
            topics=dict(
                image=topic_endpoint(topic + "/image", "sensor_msgs/msg/Image"),
                health=topic_endpoint(topic + "/health", "std_msgs/msg/String", qos="reliable"),
            ),
        ),
    )
    image = [np.full((300, 400, 3), 255, np.uint8)]

    def publish():
        pixels = image[0]
        message = Image(
            height=pixels.shape[0],
            width=pixels.shape[1],
            encoding="bgr8",
            step=pixels.shape[1] * 3,
            data=array("B", pixels.tobytes()),
        )
        message.header.stamp = node.get_clock().now().to_msg()
        raw.publish(message)
        health.publish(String(data=json.dumps(dict(mode="sim", ready=True))))

    timer = node.create_timer(0.04, publish)
    root = f"http://127.0.0.1:{center_web.server.server_port}"
    try:
        with sync_playwright() as playwright:
            browser = playwright.chromium.launch()
            page = browser.new_page()
            errors = []
            page.on("pageerror", lambda error: errors.append(str(error)))
            page.goto(root)
            page.locator("#task-session").evaluate("e=>e.open=true")
            page.select_option("#camera", "pattern_camera")
            page.select_option("#calibration-mode", "intrinsic")
            for name in CameraCalibration.pattern_configurations(dynamic_toolkit):
                page.click("#choose-pattern")
                page.select_option("#pattern-type-select", name)
                expect(page.locator("#apply-pattern")).to_be_enabled()
                expect(page.locator("#pattern-preview-container img")).to_be_visible()
                page.click("#apply-pattern")
                chosen = json.loads(page.input_value("#pattern"))
                assert chosen["pattern_id"] == name
                model = CameraCalibration(dynamic_toolkit, chosen)
                image[0] = model.pattern.generate_pattern_image()
                _, pixels, _ = model.pattern.detect_corners(image[0])
                page.fill("#session-name", name)
                page.click("#create-session")
                expect(page.locator("#selected-session")).to_contain_text(name)
                expect(page.locator("#board-status")).to_have_text(
                    f"发现 {len(pixels.reshape(-1, 2))} 个角点", timeout=10000
                )
                state = page.request.get(root + "/api/calibration/state").json()
                assert state["selected"]["pattern"] == chosen
                assert state["board"]["found"]
                np.testing.assert_allclose(
                    state["board"]["image_points"], pixels.reshape(-1, 2), rtol=0, atol=0
                )
            assert not errors
            browser.close()
    finally:
        node.destroy_timer(timer)
        announcer.close()


@pytest.mark.skipif(os.getenv("ROBOT_TEST_BROWSER") != "1", reason="requires Chromium")
def test_picker_queues_latest_edit_while_native_preview_is_running(dynamic_toolkit):
    from playwright.sync_api import expect, sync_playwright

    class SlowPreviewConsole(Console):
        active_previews = 0
        peak_previews = 0
        entered = threading.Event()

        def post(self, path, payload):
            if path != "/api/verify/pattern_preview":
                return super().post(path, payload)
            self.active_previews += 1
            self.peak_previews = max(self.peak_previews, self.active_previews)
            self.entered.set()
            try:
                time.sleep(0.8)
                return super().post(path, payload)
            finally:
                self.active_previews -= 1

    app = SlowPreviewConsole(Rehearsal(toolkit=dynamic_toolkit), "slow_native_preview")
    web = CalibrationWeb(app, "127.0.0.1", 0, root_path="/verify", api_prefix="/api/verify/")
    try:
        with sync_playwright() as playwright:
            browser = playwright.chromium.launch()
            page = browser.new_page()
            page.goto(f"http://127.0.0.1:{web.server.server_port}")
            page.click("#choose-pattern")
            page.select_option("#pattern-type-select", "isolated_coded_panel")
            assert app.entered.wait(3)
            page.fill("#modal-param-edge", "0.027")
            expect(page.locator("#apply-pattern")).to_be_enabled(timeout=8000)
            page.click("#apply-pattern")
            assert json.loads(page.input_value("#pattern"))["parameters"]["edge"] == 0.027
            assert app.peak_previews == 1
            browser.close()
    finally:
        app.close()
        web.close()
