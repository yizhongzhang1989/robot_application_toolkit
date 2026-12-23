"""Actual browser against HTTP fixtures; no ROS, robot or hardware commands."""

import copy
import os
import time

import pytest

if os.getenv("ROBOT_TEST_BROWSER") != "1":
    pytest.skip("Set ROBOT_TEST_BROWSER=1 for browser checks", allow_module_level=True)

from playwright.sync_api import expect
from test_calibration_preview_browser import preview_page as browser_fixture

preview_page = browser_fixture


def teaching_fixture(page, control, *, previous_kind="replay"):
    points = [
        dict(
            id=f"point_{i + 1:03}",
            split="validation" if (i + 1) % 6 == 0 else "fit",
            pose={"position": [i * 0.003, 0, 0.2]},
        )
        for i in range(40)
    ]
    robot = dict(
        id="arm",
        info={"joint_names": ["joint1"], "capabilities": []},
        state=dict(
            enabled=False,
            command_ready=False,
            mode="physical_teach_released",
            positions=[0.0],
            errors=[],
        ),
        control={"active": False},
    )
    data = dict(
        selected=dict(
            id="a",
            name="Recorded teaching",
            robot_id="arm",
            camera_id="camera",
            calibration_mode="eye_in_hand",
            samples=[],
        ),
        robots=[robot],
        teaching=dict(
            status="sampled", mode="continuous", recorded_count=367, revision=369, waypoints=points
        ),
        job=dict(
            id="old",
            kind=previous_kind,
            status="failed" if previous_kind == "replay" else "succeeded",
            progress=0,
            error="review the replay and confirm the board/tool setup and clear path",
        ),
    )
    control["state_data"] = data
    plan = dict(
        source_session="a",
        revision=369,
        waypoints=points,
        workspace_min=[0, -0.1, 0.1],
        workspace_max=[0.4, 0.1, 0.3],
        created_unix=time.time(),
    )

    def handler(action, payload):
        if action == "plan_teaching":
            return 200, plan
        if action == "acquire":
            # Keep full-state feedback predating acquisition for multiple polls.
            time.sleep(1.2)
            return 200, {"session_key": "fixture-key"}
        if action == "teach":
            time.sleep(1.2)
            robot["state"].update(command_ready=True, mode="idle")
            return 200, {"ok": True}
        if action == "run_teaching":
            assert payload["session_key"] == "fixture-key"
            data["job"] = dict(
                id="new", kind="automatic", status="running", progress=0, total=40, phase="moving"
            )
            return 200, data["job"]
        if action in {"heartbeat", "stop"}:
            return 200, {"ok": True}
        return 409, {"error": "unexpected operation"}

    control["post_handler"] = handler
    page.reload()
    page.wait_for_function("window.calibrationTeachingState?.waypoints.length===40")
    page.click("#task-teaching > summary")
    return data, plan


@pytest.mark.parametrize("previous_kind", ["replay", "automatic"])
def test_next_step_runs_teaching_and_keeps_start_pending(preview_page, previous_kind):
    page, control = preview_page
    data, _ = teaching_fixture(page, control, previous_kind=previous_kind)
    expect(page.locator("#automatic-status")).to_contain_text("已有 40 个示教采样点")
    page.click("#next-teaching")
    expect(page.locator("#task-capture")).to_have_js_property("open", True)
    expect(page.locator("#teaching-plan")).to_contain_text("40 个采样点")
    expect(page.locator("#automatic-status")).to_contain_text("勾选上方执行确认")
    expect(page.locator("#automatic-confirmed")).to_be_in_viewport()
    expect(page.locator("#run-teaching")).to_be_disabled()
    expect(page.locator("#replay")).to_be_disabled()
    page.check("#automatic-confirmed")
    expect(page.locator("#run-teaching")).to_be_enabled()
    page.click("#run-teaching")
    expect(page.locator("#automatic-status")).to_contain_text("正在取得")
    page.wait_for_timeout(1050)  # A full-state refresh cannot re-enable a pending start.
    expect(page.locator("#run-teaching")).to_be_disabled()
    expect(page.locator("#automatic-status")).to_contain_text("运动到采样点", timeout=10000)
    writes = [(action, payload) for action, payload in control["requests"] if action != "heartbeat"]
    assert [action for action, _ in writes] == ["plan_teaching", "acquire", "teach", "run_teaching"]
    assert writes[-1][1]["setup_confirmed"] is True
    assert writes[-1][1]["session_id"] == "a"
    data["job"].update(status="failed", error="robot did not reach sampling point")
    expect(page.locator("#automatic-status")).to_contain_text("robot did not reach sampling point")


def test_expired_plan_and_changed_teaching_explain_required_next_step(preview_page):
    page, control = preview_page
    data, plan = teaching_fixture(page, control)
    plan["created_unix"] = time.time() - 121
    page.click("#next-teaching")
    expect(page.locator("#automatic-status")).to_contain_text("计划已过期")
    expect(page.locator("#run-teaching")).to_be_disabled()
    assert [action for action, _ in control["requests"]] == ["plan_teaching"]
    plan["created_unix"] = time.time()
    page.click("#plan-teaching")
    page.check("#automatic-confirmed")
    expect(page.locator("#run-teaching")).to_be_enabled()
    # An older in-flight state response must not silently erase the new plan.
    old = copy.deepcopy(data["teaching"])
    data["teaching"]["revision"] = 368
    page.wait_for_timeout(1300)
    expect(page.locator("#run-teaching")).to_be_enabled()
    data["teaching"] = old | {"revision": 370}
    expect(page.locator("#automatic-status")).to_contain_text("记录已改变")
    expect(page.locator("#run-teaching")).to_be_disabled()
    expect(page.locator("#automatic-confirmed")).not_to_be_checked()


def test_all_saved_views_allow_solve_regardless_of_capture_prechecks(preview_page):
    page, control = preview_page
    data, _ = teaching_fixture(page, control)
    expect(page.locator("#sample-count")).to_have_value("40")
    samples = [dict(split="fit") for _ in range(15)] + [dict(split="validation") for _ in range(3)]
    samples += (
        [
            dict(split="fit", calibration_usable=False, rejection_reason="board_not_visible")
            for _ in range(10)
        ]
        + [
            dict(split="validation", calibration_usable=False, rejection_reason="board_not_visible")
            for _ in range(3)
        ]
        + [
            dict(
                split="fit", calibration_usable=False, rejection_reason="insufficient_board_corners"
            )
            for _ in range(5)
        ]
    )
    for i, sample in enumerate(samples):
        sample.update(id=f"view_{i}", image=f"{i}.png", observation={"count": 0})
    data["selected"]["samples"] = samples
    data["teaching"].update(
        status="captured",
        error="calibration worker failed: Traceback ... need at least 30 fitting views",
    )
    expect(page.locator("#teaching-status")).to_contain_text("采图完成，标定未完成")
    expect(page.locator("#teaching-status")).not_to_contain_text("Traceback")
    page.click("#task-capture > summary")
    expect(page.locator("#counts")).to_contain_text(
        "已保存 36 张 · 采集预检通过 18 张 · 预检未通过 18 张"
    )
    expect(page.locator("#solve-readiness")).to_contain_text("使用全部 36 张原图")
    expect(page.locator("#solve-readiness")).to_contain_text("本次不做独立验证")
    expect(page.locator("#solve-readiness")).to_contain_text("未检测到标定板 13 张")
    expect(page.locator("#solve-readiness")).to_contain_text("角点不足 5 张")
    expect(page.locator("#solve")).to_be_enabled()
    # A user's next sampling choice must survive periodic status refreshes.
    page.locator("#sample-count").evaluate("e=>e.value='72'")
    page.wait_for_timeout(1200)
    expect(page.locator("#sample-count")).to_have_value("72")
    data["selected"]["samples"] = samples[-1:]
    expect(page.locator("#counts")).to_contain_text("已保存 1 张")
    expect(page.locator("#solve")).to_be_enabled()
    data["selected"]["samples"] = []
    expect(page.locator("#solve")).to_be_disabled()
    assert control.get("requests", []) == []


def test_start_rejection_is_visible_beside_button_and_does_not_repeat(preview_page):
    page, control = preview_page
    teaching_fixture(page, control)
    handler = control["post_handler"]
    control["post_handler"] = lambda action, payload: (
        (409, {"error": "controller ownership unavailable"})
        if action == "acquire"
        else handler(action, payload)
    )
    page.click("#next-teaching")
    page.check("#automatic-confirmed")
    page.click("#run-teaching")
    expect(page.locator("#automatic-status")).to_contain_text("controller ownership unavailable")
    page.wait_for_timeout(1300)
    expect(page.locator("#automatic-status")).to_contain_text("自动采集未启动")
    assert [action for action, _ in control["requests"]] == ["plan_teaching", "acquire"]


def test_latched_control_fault_requires_visible_explicit_recovery(preview_page):
    page, control = preview_page
    data, _ = teaching_fixture(page, control)
    data["robots"][0]["control"]["fault"] = "cleanup_failed: stop/revocation not confirmed"
    handler = control["post_handler"]

    def recover(action, payload):
        if action == "recover":
            data["robots"][0]["control"]["fault"] = None
            return 200, {"recovered": True, "motion_resumed": False}
        return handler(action, payload)

    control["post_handler"] = recover
    page.click("#next-teaching")
    page.check("#automatic-confirmed")
    expect(page.locator("#automatic-status")).to_contain_text("需要先解除中断")
    expect(page.locator("#run-teaching")).to_be_disabled()
    expect(page.locator("#recover-automatic")).to_be_visible()
    page.click("#recover-automatic")
    expect(page.locator("#automatic-status")).to_contain_text("中断已解除")
    expect(page.locator("#run-teaching")).to_be_disabled()
    expect(page.locator("#automatic-confirmed")).not_to_be_checked()
    assert [action for action, _ in control["requests"]] == ["plan_teaching", "recover"]
    page.click("#plan-teaching")
    page.check("#automatic-confirmed")
    expect(page.locator("#run-teaching")).to_be_enabled()


@pytest.mark.parametrize("failure", ["rejection", "timeout"])
def test_heartbeat_worker_stops_after_rejection_without_resubmitting(preview_page, failure):
    page, control = preview_page
    teaching_fixture(page, control)
    page.click("#next-teaching")
    page.check("#automatic-confirmed")
    page.click("#run-teaching")
    expect(page.locator("#automatic-status")).to_contain_text("运动到采样点", timeout=10000)
    page.wait_for_function("window.calibrationHeartbeatState?.ok")

    def count():
        return sum(action == "heartbeat" for action, _ in control["requests"])

    before = count()
    page.wait_for_timeout(1600)
    assert count() - before >= 3
    handler = control["post_handler"]

    def fail(action, payload):
        if action == "heartbeat":
            if failure == "timeout":
                time.sleep(1.1)  # The response arrives after the worker's 800 ms deadline.
                return 200, {"ok": True}
            return 409, {"error": "session revoked"}
        return handler(action, payload)

    control["post_handler"] = fail
    before = count()
    expect(page.locator("#automatic-status")).to_contain_text(
        "session revoked" if failure == "rejection" else "控制会话已中断"
    )
    page.wait_for_timeout(1100)
    assert count() - before == 1  # A failed identity is never resubmitted by the worker.


def test_solving_releases_browser_heartbeat_after_motion_cleanup(preview_page):
    page, control = preview_page
    data, _ = teaching_fixture(page, control)
    page.click("#next-teaching")
    page.check("#automatic-confirmed")
    page.click("#run-teaching")
    expect(page.locator("#automatic-status")).to_contain_text("运动到采样点", timeout=10000)
    page.wait_for_function("window.calibrationHeartbeatState?.ok")
    data["job"].update(phase="solving", progress=40)
    expect(page.locator("#automatic-status")).to_contain_text("求解并生成报告")
    page.wait_for_timeout(800)
    before = sum(action == "heartbeat" for action, _ in control["requests"])
    page.wait_for_timeout(1100)
    assert sum(action == "heartbeat" for action, _ in control["requests"]) == before
    data["job"].update(status="succeeded", phase="completed")
    expect(page.locator("#automatic-status")).to_contain_text("自动采图已完成")
    data["job"]["result"] = {"solution": {"id": "solved"}}
    expect(page.locator("#automatic-status")).to_contain_text("自动采集与标定已完成")
