"""Rendered dashboards exercise the same control contract on two simulated arms.

Uses installed launches and real DDS/controllers, with no HTTP or feedback mocks.
"""

import math
import os

import pytest
import test_ros2_cross_brand_ros
from test_ros2_cross_brand_ros import completed, wait

robot = test_ros2_cross_brand_ros.robot

pytestmark = pytest.mark.skipif(
    os.environ.get("ROBOT_TEST_STANDARD_CONTROL") != "1"
    or os.environ.get("ROBOT_TEST_BROWSER") != "1",
    reason="Explicit isolated DDS and Chromium integration required",
)


def click(page, selector, endpoint, status=200):
    with page.expect_response(
        lambda r: r.url.endswith("/api/" + endpoint) and r.request.method == "POST"
    ) as pending:
        page.locator(selector).click()
    response = pending.value
    assert response.status == status, response.text()
    return response.json()


def move(page, values, duration=0.0):
    page.locator("#tab-joints").click()
    page.locator("#copy-joints").click()
    for i, value in enumerate(values):
        page.locator(f"#joint-{i}").fill(f"{math.degrees(value):.2f}")
    page.locator("#joint-duration").fill(str(duration))
    return click(page, "#execute-joints", "movej")


@pytest.fixture
def browser_ui(robot, tmp_path):
    from playwright.sync_api import expect, sync_playwright

    t, client, port = robot
    with sync_playwright() as p:
        browser = p.chromium.launch(
            headless=True, args=["--no-sandbox", "--enable-unsafe-swiftshader"]
        )
        context = browser.new_context(viewport={"width": 1440, "height": 1100})
        context.tracing.start(screenshots=True, snapshots=True, sources=True)
        context.add_init_script(
            "document.addEventListener('DOMContentLoaded', () => { document.getElementById('viewport').style.display='none'; });"
        )
        errors = []

        def open_page():
            page = context.new_page()
            page.set_default_timeout(6000)
            page.robot_asset_responses = []
            page.on(
                "response",
                lambda r: page.robot_asset_responses.append((r.url, r.status))
                if "/robot/" in r.url
                else None,
            )
            page.on("pageerror", lambda e: errors.append(str(e)))
            # Runtime readiness is not Dashboard readiness; only read-only GETs
            # may be polled. Never replay a control request on startup failure.
            import httpx

            def ready():
                try:
                    return httpx.get(f"http://127.0.0.1:{port}/api/info").status_code == 200
                except httpx.ConnectError:
                    return False

            wait(ready)
            page.goto(f"http://127.0.0.1:{port}", wait_until="domcontentloaded")
            expect(page.locator("#connection-text")).to_have_text("实时连接")
            expect(page.locator("#joint-inputs input")).to_have_count(
                len(client.state()["joint_names"])
            )
            expect(page.locator("#joint-duration")).to_have_value("0")
            return page

        page = open_page()
        try:
            yield page, client, t, context, open_page
            assert not errors, errors
        finally:
            if not page.is_closed():
                page.screenshot(path=str(tmp_path / "dashboard.png"), full_page=True)
            context.tracing.stop(path=str(tmp_path / "browser-trace.zip"))
            browser.close()


def test_rendered_joint_cartesian_stop_and_explicit_recovery(browser_ui):
    from playwright.sync_api import expect

    page, client, t, _, _ = browser_ui
    assert not client.state()["enabled"] and not client.state()["control_lease"]["active"]
    expect(page.locator("#execute-joints")).to_be_disabled()
    click(page, "#enable", "enable")
    initial = client.state()["positions"]
    for i in range(len(initial)):
        target = list(client.state()["positions"])
        target[i] += 0.02
        # Choose an inward target from model limits, independently of robot type.
        limits = client.info()["joint_limits"][i]
        if target[i] > limits["upper"]:
            target[i] -= 0.04
        result = move(page, target)
        assert result["direct_target"]
        completed(client, result)
        assert abs(client.state()["positions"][i] - initial[i]) > 0.01
    completed(client, move(page, initial, duration=0.7))
    page.locator("#tab-tcp").click()
    page.locator("#copy-tcp").click()
    x = float(page.locator("#tcp-p-0").input_value())
    page.locator("#tcp-p-0").fill(str(x + 0.002))
    completed(client, click(page, "#execute-tcp", "movel"))
    assert abs(client.state()["tcp_pose"]["position"][0] - x - 0.002) < 0.001
    page.locator("#tab-arc").click()
    page.locator("#copy-arc").click()
    x = float(page.locator("#arc-via-0").input_value())
    y = float(page.locator("#arc-via-1").input_value())
    page.locator("#arc-via-0").fill(str(x + 0.001))
    page.locator("#arc-via-1").fill(str(y + 0.001))
    page.locator("#arc-target-0").fill(str(x + 0.002))
    completed(client, click(page, "#execute-arc", "movec"))
    target = list(client.state()["positions"])
    target[0] += 0.2
    motion = move(page, target, duration=4.0)
    expect(page.locator("#execute-joints")).to_be_disabled()
    click(page, "#stop", "stop")
    assert client.motion(motion["id"])["status"] == "cancelled"
    wait(lambda: not client.state()["control_lease"]["active"])
    # The still-open Dashboard must not retain ownership and block the TCP page.
    client.acquire_control("tcp-after-dashboard-stop", ttl_s=3)
    client.release_control()
    wait(lambda: not t.read()["command_ready"])
    expect(page.locator("#enable")).to_have_text("恢复控制")
    click(page, "#enable", "enable")
    completed(client, move(page, initial))
    click(page, "#disable", "disable")
    expect(page.locator("#execute-joints")).to_be_disabled()


def test_rendered_sessions_conflict_close_and_offline_no_replay(browser_ui):
    from playwright.sync_api import expect

    page, client, t, context, open_page = browser_ui
    click(page, "#enable", "enable")
    owner = client.state()["control_lease"]["owner"]
    other = open_page()
    with other.expect_response(lambda r: r.url.endswith("/api/control/acquire")) as pending:
        other.locator("#disable").click()
    assert pending.value.status == 409
    expect(other.locator("#command-message")).to_contain_text("another control session")
    assert client.state()["control_lease"]["owner"] == owner and client.state()["enabled"]
    page.close()
    wait(lambda: not client.state()["control_lease"]["active"], timeout=5.0)
    click(other, "#enable", "enable")
    target = list(client.state()["positions"])
    target[0] += 0.5
    motion = move(other, target, duration=8.0)
    context.set_offline(True)
    wait(lambda: client.motion(motion["id"])["status"] != "running", timeout=5.0)
    wait(lambda: not client.state()["control_lease"]["active"], timeout=1.0)
    assert client.motion(motion["id"])["status"] == "cancelled"
    wait(lambda: not t.read()["ros2_control"]["claimed"])
    wait(lambda: max(map(abs, t.read()["velocities"])) < 0.002)
    held = t.read()["target_positions"]
    assert abs(held[0] - target[0]) > 0.2
    context.set_offline(False)
    expect(other.locator("#connection-text")).to_have_text("实时连接", timeout=6000)
    other.wait_for_timeout(300)
    assert t.read()["target_positions"] == held
    # A new explicit user action can recover; reconnect alone never resubmits.
    click(other, "#enable", "enable")
    target = list(client.state()["positions"])
    target[0] += 0.02
    completed(client, move(other, target))
    other.close()
    wait(lambda: not client.state()["control_lease"]["active"], timeout=5.0)


def test_rendered_model_assets_and_read_only_startup(browser_ui):
    from playwright.sync_api import expect

    page, client, t, _, _ = browser_ui
    page.locator("#viewport").evaluate("el=>el.style.display=''")
    expect(page.locator("#viewer-loading")).to_be_hidden(timeout=12000)
    # A model-loaded flag is insufficient: state updates can hide mesh load
    # errors. Verify the actual browser requests for every URDF mesh.
    import xml.etree.ElementTree as ET
    from urllib.parse import urljoin

    urdf_url = urljoin(page.url, "/robot/model.urdf")
    tree = ET.fromstring(page.request.get(urdf_url).text())
    expected = {urljoin(urdf_url, mesh.get("filename")) for mesh in tree.iter("mesh")}
    for _ in range(100):
        received = dict(page.robot_asset_responses)
        if expected <= received.keys():
            break
        page.wait_for_timeout(50)
    assert expected and expected <= received.keys(), page.robot_asset_responses
    assert all(received[url] == 200 for url in expected), page.robot_asset_responses
    expect(page.locator("#notice")).to_be_hidden()
    assert page.locator("#robot-canvas").evaluate("(c)=>c.width>0 && c.height>0")
    assert not client.state()["enabled"] and not client.state()["control_lease"]["active"]
    assert not t.read()["ros2_control"]["claimed"]
    expect(page.locator("#enable")).to_be_enabled()
    expect(page.locator("#execute-joints")).to_be_disabled()


def test_named_tcp_editor_preserves_hold_and_exports_configuration(browser_ui):
    import json

    from playwright.sync_api import expect

    page, client, transport, context, open_page = browser_ui
    before = client.state()
    if page.locator("#frames").count():
        page.locator('a[href="#frames"]').click()
    panel = page.locator(".tcp-config-panel")
    expect(panel.locator("[data-status]")).to_contain_text("当前 flange")
    panel.locator("[data-name]").fill("probe_tip")
    panel.locator('[data-value="0"]').fill("12")
    panel.locator('[data-value="2"]').fill("140")
    panel.locator('[data-action="save"]').click()
    expect(panel.locator("[data-status]")).to_contain_text("当前 probe_tip")
    assert client.frames()["tool"]["position"] == [0.012, 0, 0.14]
    after = client.state()
    assert after["positions"] == before["positions"]
    assert after["target_positions"] == before["target_positions"]
    assert not after["enabled"]
    with page.expect_download() as downloaded:
        panel.locator('[data-action="export"]').click()
    data = json.load(open(downloaded.value.path()))
    assert data["tcp"]["active"] == "probe_tip"
    panel.locator("[data-select]").select_option("flange")
    panel.locator('[data-action="activate"]').click()
    expect(panel.locator("[data-status]")).to_contain_text("当前 flange")
    assert client.frames()["tool"]["position"] == [0, 0, 0]
