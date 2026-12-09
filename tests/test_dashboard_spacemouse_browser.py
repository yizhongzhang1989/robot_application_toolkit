"""Synthetic Joy -> actual Chromium -> DDS -> both simulated arms (no hardware)."""

import os

import pytest
import test_dashboard_realtime_browser
import test_ros2_cross_brand_ros
from test_dashboard_realtime_browser import stopped
from test_ros2_cross_brand_browser import click
from test_ros2_cross_brand_ros import wait

ui = test_dashboard_realtime_browser.ui
robot = test_ros2_cross_brand_ros.robot

pytestmark = [
    pytest.mark.skipif(
        os.environ.get("ROBOT_TEST_STANDARD_CONTROL") != "1"
        or os.environ.get("ROBOT_TEST_BROWSER") != "1",
        reason="Explicit isolated DDS and Chromium integration required",
    ),
    pytest.mark.parametrize("robot", ["piper_control", "nero_control"], indirect=True),
]


@pytest.fixture
def mouse(ui):
    from sensor_msgs.msg import Joy

    page, client, *_ = ui
    node = client._node
    publisher = node.create_publisher(Joy, "/spacenav/joy", 1)
    control = {"axes": [0.0] * 6, "publish": False, "age": 0.0}

    def publish():
        if not control["publish"]:
            return
        message = Joy()
        from rclpy.time import Time

        message.header.stamp = Time(
            nanoseconds=node.get_clock().now().nanoseconds - int(control["age"] * 1e9)
        ).to_msg()
        message.axes = control["axes"]
        message.buttons = [0, 0]
        publisher.publish(message)

    timer = node.create_timer(0.02, publish)
    try:
        yield control
    finally:
        node.destroy_timer(timer)
        node.destroy_publisher(publisher)


def connected(page):
    page.wait_for_function("!document.querySelector('[value=spacemouse]').disabled")


def start(page, mouse):
    mouse["publish"] = True
    mouse["axes"] = [0.0] * 6
    connected(page)
    click(page, "#enable", "enable")
    page.locator("#realtime-mode").select_option("spacemouse")
    page.locator("#realtime-spacemouse").click()
    page.wait_for_function(
        "document.getElementById('realtime-status').textContent.includes('控制中')"
    )


def test_open_menu_is_stable_under_feedback_and_input_polling(ui, mouse):
    from playwright.sync_api import expect

    page, client, _, _, requests, _ = ui
    option = page.locator('[value="spacemouse"]')
    for available in (False, True):
        mouse["publish"] = available
        if available:
            connected(page)
            expect(option).to_have_text("SpaceMouse")
        else:
            expect(option).to_be_disabled()
        page.evaluate("""() => {
          window.menuChanges = [];
          window.menuObserver = new MutationObserver(records => menuChanges.push(...records.map(r =>
            ({target: r.target.tagName, value: r.target.value, attribute: r.attributeName, type: r.type}))));
          for (const id of ['realtime-mode', 'realtime-range'])
            menuObserver.observe(document.getElementById(id), {attributes: true, childList: true, subtree: true});
        }""")
        page.locator("#realtime-mode").click()
        page.wait_for_timeout(1500)  # Multiple Joy polls and dozens of ROS updates.
        changes = page.evaluate("() => { menuObserver.disconnect(); return menuChanges; }")
        page.keyboard.press("Escape")
        assert not changes, changes
        expect(page.locator("#realtime-mode")).to_have_value("off")
    assert not requests
    assert not client.state()["enabled"] and not client.state()["control_lease"]["active"]


def test_detection_neutral_gate_motion_center_stop_and_recovery(ui, mouse):
    from playwright.sync_api import expect

    page, client, t, _, requests, responses = ui
    expect(page.locator('[value="spacemouse"]')).to_be_disabled()
    mouse["publish"] = True
    mouse["axes"] = [0.25, 0.0, 0.0, 0.0, 0.0, 0.0]
    connected(page)
    assert not client.state()["enabled"] and not client.state()["control_lease"]["active"]
    page.locator("#realtime-mode").select_option("spacemouse")
    expect(page.locator("#realtime-spacemouse")).to_be_disabled()
    click(page, "#enable", "enable")
    page.locator("#realtime-spacemouse").click()
    page.wait_for_timeout(250)
    assert not requests  # Deflected on entry must never move.
    expect(page.locator("#realtime-status")).to_contain_text("回中")
    mouse["axes"] = [0.0] * 6
    page.wait_for_function(
        "document.getElementById('realtime-status').textContent.includes('控制中')"
    )
    before = client.state()["tcp_pose"]["position"][0]
    mouse["axes"] = [0.25, 0.0, 0.0, 0.0, 0.0, 0.0]
    wait(lambda: client.state()["tcp_pose"]["position"][0] - before > 0.001)
    mouse["axes"] = [0.0] * 6
    page.wait_for_timeout(250)
    held = client.state()["positions"]
    page.wait_for_timeout(250)
    assert max(abs(a - b) for a, b in zip(held, client.state()["positions"])) < 0.001
    assert any(body and any(body.get("linear", [])) for _, _, body in requests)
    orientation = client.state()["tcp_pose"]["orientation"]
    mouse["axes"] = [0.0, 0.0, 0.0, 0.0, 0.0, 0.25]
    wait(
        lambda: sum(
            (a - b) ** 2 for a, b in zip(orientation, client.state()["tcp_pose"]["orientation"])
        )
        > 1e-6
    )
    mouse["axes"] = [0.0] * 6
    page.wait_for_timeout(100)  # Pump Playwright's queued network observations.
    assert any(body and any(body.get("angular", [])) for _, _, body in requests)
    page.locator("#realtime-spacemouse").click()
    stopped(page, t)
    assert not client.state()["control_lease"]["active"]
    count = len(requests)
    mouse["axes"] = [0.25, 0.0, 0.0, 0.0, 0.0, 0.0]
    page.wait_for_timeout(300)
    assert len(requests) == count
    responses.assert_accepted_or_fenced()
    # Explicit restart still requires a new centered sample.
    page.locator("#realtime-spacemouse").click()
    page.wait_for_timeout(200)
    assert len(requests) == count
    mouse["axes"] = [0.0] * 6
    page.wait_for_function(
        "document.getElementById('realtime-status').textContent.includes('控制中')"
    )
    page.keyboard.press("Escape")
    stopped(page, t)


@pytest.mark.parametrize(
    "failure", ["timeout", "stale_stamp", "invalid", "blur", "external_stop", "publisher_conflict"]
)
def test_interruptions_stop_and_do_not_resume(ui, mouse, failure):
    from sensor_msgs.msg import Joy

    page, client, t, _, requests, _ = ui
    start(page, mouse)
    before = client.state()["tcp_pose"]["position"][0]
    mouse["axes"] = [0.25, 0.0, 0.0, 0.0, 0.0, 0.0]
    wait(lambda: client.state()["tcp_pose"]["position"][0] - before > 0.0005)
    extra = None
    if failure == "timeout":
        mouse["publish"] = False
    elif failure == "stale_stamp":
        mouse["age"] = 1.0
    elif failure == "invalid":
        mouse["axes"] = [float("nan")] * 6
    elif failure == "blur":
        page.evaluate("window.dispatchEvent(new Event('blur'))")
    elif failure == "external_stop":
        client.stop()
    else:
        extra = client._node.create_publisher(Joy, "/spacenav/joy", 1)
    try:
        stopped(page, t)
        wait(lambda: not client.state()["control_lease"]["active"])
        if extra is not None:
            client._node.destroy_publisher(extra)
            extra = None
        mouse.update(publish=True, age=0.0, axes=[0.0] * 6)
        connected(page)
        count = len(requests)
        mouse["axes"] = [0.25, 0.0, 0.0, 0.0, 0.0, 0.0]
        page.wait_for_timeout(300)
        assert len(requests) == count
        assert not t.read()["command_ready"]
    finally:
        if extra is not None:
            client._node.destroy_publisher(extra)


def test_spacemouse_does_not_take_over_another_producer(ui, mouse):
    from playwright.sync_api import expect

    page, client, _, _, requests, _ = ui
    client.acquire_control("other-producer", ttl_s=30.0)
    client.enable()
    mouse["publish"] = True
    connected(page)
    page.locator("#realtime-mode").select_option("spacemouse")
    with page.expect_response(lambda r: r.url.endswith("/api/control/acquire")) as response:
        page.locator("#realtime-spacemouse").click()
    assert response.value.status == 409
    expect(page.locator("#realtime-spacemouse")).to_have_text("开始 SpaceMouse")
    mouse["axes"] = [0.25, 0.0, 0.0, 0.0, 0.0, 0.0]
    page.wait_for_timeout(250)
    assert not requests
    assert client.state()["control_lease"]["owner"] == "other-producer"
    client.release_control()
