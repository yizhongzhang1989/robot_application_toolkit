"""Native toolkit picker, independent verification geometry, and reviewed-plan binding."""

import copy
import json
import os
from pathlib import Path

import numpy as np
import pytest
from robot_calibration import CameraCalibration
from robot_calibration_ros.calibration.patterns import pattern_resource
from robot_calibration_ros.calibration.web import CalibrationWeb
from robot_calibration_ros.tcp_verification.board import Board
from robot_calibration_ros.tcp_verification.node import Rehearsal
from robot_calibration_ros.tcp_verification.recipe import DEFAULTS, recipe
from robot_calibration_ros.tcp_verification.session import Console

TOOLKIT = Path(__file__).resolve().parents[2] / "third_party/camera_calibration_toolkit"


def pattern(width=4):
    spec = CameraCalibration.pattern_configurations(TOOLKIT)["grid_board"]
    params = {v["name"]: v["default"] for v in spec["parameters"]}
    params.update(width=width, height=4, marker_size=0.022, marker_spacing=0.0066)
    return CameraCalibration(
        TOOLKIT, dict(pattern_id="grid_board", parameters=params)
    ).pattern_config


def test_toolkit_resources_are_served_from_original_checkout_and_current_schema(monkeypatch):
    for name in ("pattern-modal.js", "chessboard-config.js"):
        response = pattern_resource(TOOLKIT, "/calibration-assets/toolkit/" + name)
        assert response[1] == (TOOLKIT / "web/static/js" / name).read_bytes()
    assert pattern_resource(TOOLKIT, "/calibration-assets/toolkit/../../secret") is None
    replacement = {"upstream_added_pattern": {"parameters": []}}
    monkeypatch.setattr(CameraCalibration, "pattern_configurations", lambda _: replacement)
    for endpoint in ("/api/calibration/patterns", "/api/verify/patterns"):
        assert json.loads(pattern_resource(TOOLKIT, endpoint)[1]) == replacement


def test_verification_board_is_independent_of_camera_calibration_and_sealed():
    original = CameraCalibration(TOOLKIT, pattern(3))
    bundle = dict(
        cameras=dict(
            camera=dict(
                intrinsics={"identity": "keep this lens"},
                extrinsics=dict(
                    mount="base",
                    robot_id="robot",
                    board_frame="original",
                    camera_to_base=np.eye(4).tolist(),
                ),
            )
        ),
        boards=dict(
            original=dict(
                robot_id="robot",
                pattern=original.pattern_config,
                pattern_sha256=original.pattern_sha256,
            )
        ),
    )
    before = copy.deepcopy(bundle)
    board = Board(TOOLKIT, bundle, "camera", "robot", pattern=pattern(4))
    assert len(board.objects) == 64
    assert len(Board(TOOLKIT, bundle, "camera", "robot").objects) == 48
    assert bundle == before and board.lens == bundle["cameras"]["camera"]["intrinsics"]
    # A different board may be used even if the old board is no longer installed.
    bundle["boards"] = {}
    assert len(Board(TOOLKIT, bundle, "camera", "robot", pattern=pattern(4)).objects) == 64
    other = Board(TOOLKIT, bundle, "camera", "robot", pattern=pattern(3))
    with pytest.raises(ValueError, match="frozen geometry"):
        other.verify_geometry(
            dict(
                reference=dict(pose=dict(board_to_camera=np.eye(4).tolist())),
                pattern_sha256=board.workflow.pattern_sha256,
            )
        )


@pytest.mark.parametrize("bad", [[], "grid_board", {}, {"pattern_id": "grid_board"}])
def test_bad_pattern_does_not_enter_recipe(bad):
    with pytest.raises(ValueError, match="标定板"):
        recipe(dict(DEFAULTS, pattern=bad))


def test_existing_recipes_keep_calibration_board_and_all_registered_boards_can_preview():
    old = {k: v for k, v in DEFAULTS.items() if k != "pattern"}
    assert recipe(old)["pattern"] is None
    app = Console(Rehearsal(toolkit=TOOLKIT), "test")
    try:
        result = app.post(
            "/api/verify/pattern_preview",
            {"pattern": {"pattern_id": "standard_chessboard", "parameters": {}}},
        )
        assert result["png"] and result["pattern"]["pattern_id"] == "standard_chessboard"
    finally:
        app.close()


@pytest.mark.skipif(os.getenv("ROBOT_TEST_BROWSER") != "1", reason="requires Chromium")
def test_native_picker_preview_refresh_and_changed_board_cannot_execute_old_route():
    from playwright.sync_api import expect, sync_playwright

    app = Console(Rehearsal(toolkit=TOOLKIT), "pattern_test")
    web = CalibrationWeb(app, "127.0.0.1", 0, root_path="/verify", api_prefix="/api/verify/")
    try:
        with sync_playwright() as playwright:
            browser = playwright.chromium.launch()
            page = browser.new_page()
            errors = []
            page.on("pageerror", lambda error: errors.append(str(error)))
            url = f"http://127.0.0.1:{web.server.server_port}"
            page.goto(url)
            page.click("#choose-pattern")
            page.select_option("#pattern-type-select", "grid_board")
            page.fill("#modal-param-width", "4")
            page.fill("#modal-param-height", "4")
            page.fill("#modal-param-marker_size", "0.022")
            page.fill("#modal-param-marker_spacing", "0.0066")
            expect(page.locator("#apply-pattern")).to_be_enabled()
            expect(page.locator("#pattern-preview-container img")).to_be_visible()
            page.click("#apply-pattern")
            chosen = json.loads(page.input_value("#pattern"))
            assert chosen["parameters"]["marker_spacing"] == pytest.approx(0.0066)
            page.click("#preview")
            expect(page.locator("#points tr")).to_have_count(64)
            expect(page.locator("#confirmed")).to_be_enabled()
            assert page.request.get(url + "/pattern.json").json() == chosen
            page.reload()
            expect(page.locator("#confirmed")).to_be_enabled()
            assert json.loads(page.input_value("#pattern")) == chosen
            page.click("#choose-pattern")
            page.fill("#modal-param-width", "3")
            expect(page.locator("#apply-pattern")).to_be_enabled()
            page.click("#apply-pattern")
            expect(page.locator("#confirmed")).to_be_disabled()
            changed = copy.deepcopy(app.state()["config"])
            changed["pattern"] = json.loads(page.input_value("#pattern"))
            response = page.request.post(
                url + "/api/verify/execute",
                data=dict(config=changed, sha=app.state()["sha"], confirmed=True),
            )
            assert response.status == 409 and app.state()["status"] == "ready"
            page.click("#preview")
            expect(page.locator("#points tr")).to_have_count(48)
            expect(page.locator("#confirmed")).to_be_enabled()
            page.fill("#pattern", "{invalid")
            expect(page.locator("#preview")).to_be_disabled()
            page.click("#use-calibration-pattern")
            page.click("#preview")
            expect(page.locator("#points tr")).to_have_count(20)
            assert not errors
            browser.close()
    finally:
        app.close()
        web.close()
