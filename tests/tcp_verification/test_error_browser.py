"""Actual page error rendering through local HTTP; no ROS or hardware actions."""

import json
import os
import urllib.error
import urllib.request

import pytest
from robot_calibration_ros.calibration.web import CalibrationWeb
from robot_calibration_ros.tcp_verification.node import Rehearsal
from robot_calibration_ros.tcp_verification.session import Console


def test_web_failure_returns_reason_for_unexpected_or_empty_exceptions():
    class Broken:
        def get(self, path):
            if path == "/empty":
                raise TimeoutError()
            raise TypeError("Invalid source image shape")

    web = CalibrationWeb(Broken(), "127.0.0.1", 0)
    try:
        for path, code, reason in (
            ("/empty", 409, "TimeoutError"),
            ("/bad", 500, "Invalid source image shape"),
        ):
            with pytest.raises(urllib.error.HTTPError) as caught:
                urllib.request.urlopen(
                    f"http://127.0.0.1:{web.server.server_port}{path}", timeout=2
                )
            assert caught.value.code == code
            assert json.load(caught.value)["error"] == reason
    finally:
        web.close()


@pytest.mark.skipif(os.getenv("ROBOT_TEST_BROWSER") != "1", reason="requires Chromium")
def test_dashboard_preserves_backend_details_and_explains_transport_errors():
    from playwright.sync_api import expect, sync_playwright

    app = Console(Rehearsal(), "error_display_test")
    web = CalibrationWeb(app, "127.0.0.1", 0, root_path="/verify", api_prefix="/api/verify/")
    try:
        with sync_playwright() as playwright:
            browser = playwright.chromium.launch()
            page = browser.new_page()
            page.goto(f"http://127.0.0.1:{web.server.server_port}")
            expect(page.locator("#point-distance")).to_have_value("0")
            reason = (
                '第 91 段：J1=86.3295°，允许 [-85,85]° <img src=x onerror="window.injected=true">'
            )
            page.route(
                "**/api/verify/state",
                lambda route: route.fulfill(
                    status=409, content_type="application/json", body=json.dumps({"error": reason})
                ),
            )
            expect(page.locator("#error")).to_contain_text(reason)
            expect(page.locator("#error")).to_contain_text("HTTP 409")
            assert page.evaluate("window.injected===undefined")
            page.unroute("**/api/verify/state")
            page.route(
                "**/api/verify/state",
                lambda route: route.fulfill(
                    status=200, content_type="text/plain", body="invalid response"
                ),
            )
            expect(page.locator("#error")).to_contain_text("无效的 JSON")
            page.unroute("**/api/verify/state")
            page.route("**/api/verify/state", lambda route: route.abort("connectionrefused"))
            expect(page.locator("#error")).to_contain_text("/api/verify/state")
            expect(page.locator("#error")).to_contain_text("Failed to fetch")
            browser.close()
    finally:
        web.close()
        app.close()


@pytest.mark.skipif(os.getenv("ROBOT_TEST_BROWSER") != "1", reason="requires Chromium")
def test_dashboard_shows_declared_execution_and_all_observed_rates_without_html():
    from playwright.sync_api import expect, sync_playwright
    from robot_application_toolkit.sequence_capabilities import describe_profile
    from test_ros_sequence import scene

    app = Console(Rehearsal(), "capabilities_display_test")
    web = CalibrationWeb(app, "127.0.0.1", 0, root_path="/verify", api_prefix="/api/verify/")
    try:
        with sync_playwright() as playwright:
            browser = playwright.chromium.launch()
            page = browser.new_page()
            page.goto(f"http://127.0.0.1:{web.server.server_port}")
            expect(page.locator("#point-distance")).to_have_value("0")
            capabilities = describe_profile(scene()[-1])
            capabilities["rate_basis"] = '<img src=x onerror="window.injected=true">'
            text = page.evaluate(
                """capabilities=>{
                renderRates(config(),null,false,{capabilities});
                return rateFeedback({rate_feedback:[
                  {label:'SpeedL',values:[50,100],unit:'%'},
                  {label:'AccL',values:[50],unit:'%'}]});
            }""",
                capabilities,
            )
            assert text == " · 控制器反馈 SpeedL {50, 100}% / AccL 50%"
            page.locator("#sequence-capabilities summary").click()
            expect(page.locator("#capability-values")).to_contain_text("MoveIt 2 / Pilz")
            expect(page.locator("#capability-values")).to_contain_text("FollowJointTrajectory")
            assert page.locator("#capability-values img").count() == 0
            assert page.evaluate("window.injected===undefined")
            page.evaluate("renderRates(config(),null,false,null)")
            expect(page.locator("#sequence-capabilities")).to_be_hidden()
            assert page.evaluate("rateFeedback({speed:100,acceleration:100})") == ""
            browser.close()
    finally:
        web.close()
        app.close()


@pytest.mark.skipif(os.getenv("ROBOT_TEST_BROWSER") != "1", reason="requires Chromium")
@pytest.mark.parametrize(
    "outcome",
    [
        "completed",
        "rehearsed",
        "failed",
        "stopping",
        "running",
        "unknown",
        "different",
        "unconfirmed",
        "new_owner",
    ],
)
def test_late_heartbeat_error_checks_matching_terminal_state_before_reporting(outcome):
    """Real HTTP rejection and page handler; all task states are synthetic."""
    from playwright.sync_api import expect, sync_playwright

    app = Console(Rehearsal(), "heartbeat_completion_test")
    web = CalibrationWeb(app, "127.0.0.1", 0, root_path="/verify", api_prefix="/api/verify/")
    snapshot = app.state()
    snapshot.update(
        mode="sim" if outcome == "rehearsed" else "hardware",
        sha="b" * 64 if outcome == "different" else "a" * 64,
        status={"running": "executing", "different": "completed", "unconfirmed": "completed"}.get(
            outcome, outcome
        ),
        error="相机断开，任务已中断" if outcome == "failed" else "",
        progress=dict(stop_confirmed=outcome != "unconfirmed", pending=False),
    )
    requests = []
    try:
        with sync_playwright() as playwright:
            browser = playwright.chromium.launch()
            page = browser.new_page()
            # Hold periodic polling so the heartbeat failure wins the exact
            # race reported on site. Direct fresh-state lookup still uses HTTP.
            page.add_init_script("""{
                const interval=window.setInterval, timeout=window.setTimeout;
                window.setInterval=(fn,ms,...args)=>ms===300?0:interval(fn,ms,...args);
                window.setTimeout=(fn,ms,...args)=>ms===450?0:timeout(fn,ms,...args);
            }""")
            page.goto(f"http://127.0.0.1:{web.server.server_port}")
            expect(page.locator("#point-distance")).to_have_value("0")

            def heartbeat_rejected(route):
                requests.append("heartbeat")
                if outcome == "new_owner":
                    page.evaluate("token='new-owner';localError='new task diagnostic'")
                route.fulfill(status=409, json={"error": "执行会话已失效"})

            def fresh_state(route):
                requests.append("state")
                route.fulfill(
                    status=503 if outcome == "unknown" else 200,
                    json={"error": "状态服务不可用"} if outcome == "unknown" else snapshot,
                )

            page.route("**/api/verify/heartbeat", heartbeat_rejected)
            page.route("**/api/verify/state", fresh_state)
            result = page.evaluate("""async()=>{
                state={...state,sha:'a'.repeat(64),status:'executing'};
                token='old-owner';localError='';
                await heartbeat();
                return {error:localError,token,status:state.status,text:document.querySelector('#error').textContent};
            }""")
            assert requests.count("heartbeat") == 1
            if outcome == "new_owner":
                assert result["token"] == "new-owner"
                assert result["error"] == "new task diagnostic"
                assert "state" not in requests
            else:
                assert requests.count("state") >= 1
                assert result["token"] is None
                if outcome in ("completed", "rehearsed", "failed", "stopping"):
                    assert result["error"] == ""
                    assert result["status"] == outcome
                    if outcome == "failed":
                        assert snapshot["error"] in result["text"]
                else:
                    assert "执行心跳失败" in result["error"]
                    assert "HTTP 409" in result["error"]
                    if outcome == "unknown":
                        assert "状态服务不可用" in result["error"]
            browser.close()
    finally:
        web.close()
        app.close()
