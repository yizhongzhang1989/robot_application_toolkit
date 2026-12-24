"""Portable TCP verification web/node transport, with no hardware backend."""

import json
import os
import subprocess
import sys
import time
import uuid

import pytest

if os.environ.get("ROBOT_TEST_ROS") != "1" or os.environ.get("ROBOT_TEST_BROWSER") != "1":
    pytest.skip("requires isolated DDS and Chromium", allow_module_level=True)

import rclpy
from playwright.sync_api import expect, sync_playwright
from std_msgs.msg import String
from std_srvs.srv import Trigger

pytestmark = pytest.mark.ros


def test_dashboard_ros_status_cancel_and_browser_loss(tmp_path):
    assert os.environ["ROS_LOCALHOST_ONLY"] == "1" and int(os.environ["ROS_DOMAIN_ID"]) not in (
        0,
        42,
        187,
    )
    station = "verify_" + uuid.uuid4().hex[:8]
    program = (
        "import importlib.abc, sys\n"
        "class Block(importlib.abc.MetaPathFinder):\n"
        " def find_spec(self, fullname, *args):\n"
        "  if fullname.split('.')[0] in {'station_runtime', 'mmc_coin_battery_station', 'dobot_control'}:\n"
        "   raise RuntimeError(fullname)\n"
        "sys.meta_path.insert(0, Block())\n"
        "from robot_calibration_ros.tcp_verification.node import Rehearsal, serve\n"
        f"serve(Rehearsal(),'{station}',0)"
    )
    process = subprocess.Popen(
        [sys.executable, "-c", program], cwd=tmp_path, stdout=subprocess.PIPE, text=True
    )
    rclpy.init()
    node = rclpy.create_node("verify_test_" + station)
    messages = []
    root = f"/{station}/tcp_verification"
    node.create_subscription(
        String, root + "/state", lambda msg: messages.append(json.loads(msg.data)), 1
    )
    cancel = node.create_client(Trigger, root + "/cancel")
    try:
        import select

        assert select.select([process.stdout], [], [], 10)[0]
        url = process.stdout.readline().split()[-1]
        assert url.startswith("http://127.0.0.1:")
        assert cancel.wait_for_service(timeout_sec=6)
        with sync_playwright() as pw:
            browser = pw.chromium.launch()
            page = browser.new_page()
            errors = []
            page.on("pageerror", lambda exc: errors.append(str(exc)))
            page.goto(url)
            expect(page.locator("#model-status")).to_contain_text("演练 · 合成基座坐标")
            expect(page.locator('input[name="task"]')).to_have_count(0)
            expect(page.locator("#row-probe")).to_have_count(0)
            expect(page.locator("#path-mode")).to_have_value("straight")
            page.select_option("#path-mode", "rounded")
            page.fill("#point-distance", "2")
            for stage in ("traverse", "approach", "lift", "return"):
                page.fill("#speed-" + stage, "100")
                page.fill("#acceleration-" + stage, "100")
            page.click("#preview")
            expect(page.locator("#points tr")).to_have_count(20)
            expect(page.locator("#confirmed")).to_be_enabled()
            cells = page.locator("#points tr").first.locator("td")
            assert float(cells.nth(5).inner_text()) - float(cells.nth(4).inner_text()) == 2
            page.fill("#point-distance", "-0.5")
            expect(page.locator("#confirmed")).to_be_disabled()
            page.click("#preview")
            expect(page.locator("#confirmed")).to_be_enabled()
            assert float(cells.nth(5).inner_text()) - float(cells.nth(4).inner_text()) == -0.5
            page.reload()
            expect(page.locator("#point-distance")).to_have_value("-0.5")
            expect(page.locator("#path-mode")).to_have_value("rounded")
            page.select_option("#path-mode", "straight")
            expect(page.locator("#confirmed")).to_be_disabled()
            page.select_option("#path-mode", "rounded")
            page.fill("#speed-lift", "61")
            expect(page.locator("#confirmed")).to_be_disabled()
            page.click("#preview")
            expect(page.locator("#confirmed")).to_be_enabled()
            page.fill("#acceleration-lift", "37")
            expect(page.locator("#confirmed")).to_be_disabled()
            page.click("#preview")
            page.check("#confirmed")
            page.click("#execute")
            expect(page.locator("#status")).to_have_text("演练进行中")
            deadline = time.monotonic() + 3
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.2)
                if messages and messages[-1]["status"] == "executing":
                    break
            assert messages[-1]["status"] == "executing"
            assert messages[-1]["config"]["point_distance_mm"] == -0.5
            assert "probe" not in messages[-1]["config"]["speeds"]
            assert messages[-1]["config"]["speeds"]["lift"] == 61
            assert messages[-1]["config"]["accelerations"]["lift"] == 37
            assert messages[-1]["config"]["accelerations"]["return"] == 100
            future = cancel.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=2)
            assert future.result().success
            expect(page.locator("#status")).to_have_text("任务已中断")
            page.click("#preview")
            page.check("#confirmed")
            page.route("**/api/verify/heartbeat", lambda route: route.abort())
            page.click("#execute")
            expect(page.locator("#error")).to_contain_text("心跳超时")
            expect(page.locator("#execute")).to_be_disabled()
            # Polling used to replace the selected text even with identical data.
            page.locator("#error").evaluate(
                """el => {
                    const range = document.createRange();
                    range.selectNodeContents(el);
                    getSelection().removeAllRanges();
                    getSelection().addRange(range);
                }"""
            )
            for _ in range(2):
                page.wait_for_event("response", predicate=lambda r: r.url.endswith("/verify/state"))
            assert "心跳超时" in page.evaluate("getSelection().toString()")
            # Render saved hardware outcomes only; the isolated server remains
            # a rehearsal backend with hardware imports explicitly blocked.
            saved = page.request.get(url + "/api/verify/state").json()
            saved.update(
                mode="hardware", status="failed", error="USB: No fresh USB frame before deadline"
            )
            saved["progress"].update(motion_completed=True, stop_confirmed=True)
            page.route("**/api/verify/state", lambda route: route.fulfill(json=saved))
            expect(page.locator("#status")).to_have_text("运动完成，后续检查失败")
            expect(page.locator("#hint")).to_contain_text("整体验证尚未通过")
            expect(page.locator("#execute")).to_be_disabled()
            saved["progress"]["motion_completed"] = False
            expect(page.locator("#status")).to_have_text("验证失败")
            assert not errors
            browser.close()
    finally:
        process.terminate()
        process.wait(8)
        node.destroy_node()
        rclpy.try_shutdown()
    assert process.returncode == 0
