"""Same atomic impedance parameter contract on Piper and Nero; simulated plants."""

import os
import signal
import socket
import subprocess
import time
import uuid

import pytest
import yaml
from test_ros2_cross_brand_ros import wait

pytestmark = pytest.mark.skipif(
    os.environ.get("ROBOT_TEST_STANDARD_CONTROL") != "1",
    reason="Explicit isolated DDS integration required",
)


@pytest.fixture(params=["piper_control", "nero_control"])
def impedance_robot(request, tmp_path):
    from robot_application_toolkit.ros2_control import Ros2ControlTransport
    from robot_application_toolkit.ros_state import RosRobotClient

    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
    assert int(os.environ["ROS_DOMAIN_ID"]) not in (0, 42)
    namespace = "/impedance_test_" + uuid.uuid4().hex[:8]
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    command = [
        "ros2",
        "launch",
        request.param,
        "control.launch.py",
        "backend:=sim",
        "namespace:=" + namespace,
        "dashboard_port:=" + str(port),
    ]
    if request.param == "nero_control":
        config = tmp_path / "nero.yaml"
        config.write_text(yaml.safe_dump(dict(namespace=namespace, joint_mode="impedance")))
        command.append("config:=" + str(config))
    log = tmp_path / "launch.log"
    with log.open("w") as stream:
        process = subprocess.Popen(
            command, stdout=stream, stderr=subprocess.STDOUT, start_new_session=True, cwd=tmp_path
        )
    t = Ros2ControlTransport(namespace, node_name="impedance_observer")
    client = RosRobotClient(namespace=namespace, timeout=5.0)
    try:
        t.ready(timeout=12.0)
        wait(lambda: client.state().get("connected"))
        yield t, client, port, request.param, tmp_path
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=12.0)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=3.0)
                pytest.fail("Launch did not shut down cleanly\n" + log.read_text())
        client.close()
        t.close()
        assert process.returncode == 0, log.read_text()


def test_same_atomic_parameters_and_live_write_revision(impedance_robot):
    from rcl_interfaces.srv import SetParametersAtomically
    from rclpy.parameter import Parameter

    t, client, _, _, _ = impedance_robot
    before = t.read()
    assert not before["enabled"]
    original = before["impedance"]
    count = len(before["joint_names"])
    p = t.node.create_client(
        SetParametersAtomically, "hardware/set_parameters_atomically", callback_group=t.group
    )
    try:
        for bad in ([0.0] * count, [float("nan")] * count, [1.0] * (count + 1)):
            request = SetParametersAtomically.Request(
                parameters=[
                    Parameter(
                        "impedance.stiffness", Parameter.Type.DOUBLE_ARRAY, [12.0] * count
                    ).to_parameter_msg(),
                    Parameter(
                        "impedance.damping", Parameter.Type.DOUBLE_ARRAY, bad
                    ).to_parameter_msg(),
                ]
            )
            result = t.call(p, request)
            assert not result.result.successful
            time.sleep(0.06)
            assert t.read()["impedance"]["revision"] == original["revision"]
            assert t.read()["impedance"]["stiffness"] == original["stiffness"]
    finally:
        t.node.destroy_client(p)
    t.configure_driver_parameters(
        {"impedance.stiffness": [12.0] * count, "impedance.damping": [1.0] * count}
    )
    assert not t.read()["enabled"] and t.read()["positions"] == before["positions"]
    t.set_enabled(True)
    t.select(t.position_controller)
    target = list(t.read()["positions"])
    target[-1] += 0.04
    t.position(target)
    wait(lambda: abs(t.read()["positions"][-1] - before["positions"][-1]) > 0.005)
    t.configure_driver_parameters(
        {"impedance.stiffness": [13.0] * count, "impedance.damping": [1.1] * count}
    )
    wait(lambda: t.read()["impedance"]["applied_revision"] == t.read()["impedance"]["revision"])
    assert t.read()["command_ready"] and not t.read()["errors"]
    assert t.read()["target_positions"] == pytest.approx(target)
    t.hold()
    wait(lambda: not t.read()["command_ready"])
    t.set_enabled(True)
    assert t.read()["command_ready"]
    t.hold()


@pytest.mark.skipif(
    os.environ.get("ROBOT_TEST_BROWSER") != "1", reason="Explicit Chromium integration required"
)
def test_nero_rendered_gain_editor_updates_during_motion_and_rejects_stale_revision(
    impedance_robot,
):
    t, client, port, package, directory = impedance_robot
    if package != "nero_control":
        pytest.skip("Piper has its own rendered settings editor coverage")
    import httpx
    from playwright.sync_api import expect, sync_playwright
    from test_ros2_cross_brand_browser import click, move

    def ready():
        try:
            return httpx.get(f"http://127.0.0.1:{port}/api/info").status_code == 200
        except httpx.ConnectError:
            return False

    wait(ready)
    with sync_playwright() as p:
        browser = p.chromium.launch(
            headless=True, args=["--no-sandbox", "--enable-unsafe-swiftshader"]
        )
        context = browser.new_context(viewport={"width": 1440, "height": 1100})
        context.add_init_script(
            "document.addEventListener('DOMContentLoaded',()=>document.getElementById('viewport').style.display='none')"
        )
        page = context.new_page()
        page.set_default_timeout(6000)
        errors = []
        page.on("pageerror", lambda e: errors.append(str(e)))
        try:
            page.goto(f"http://127.0.0.1:{port}", wait_until="domcontentloaded")
            expect(page.locator("#impedance-stiffness-0")).to_have_value("10")
            assert not client.state()["enabled"]
            click(page, "#enable", "enable")
            q = client.state()["positions"]
            q[0] += 0.05
            motion = move(page, q, 3.0)
            page.locator("#impedance-stiffness-0").fill("11")
            with page.expect_response(
                lambda r: r.url.endswith("/api/settings") and r.request.method == "POST"
            ) as pending:
                page.locator("#impedance-apply").click()
            response = pending.value
            assert response.status == 200, response.text()
            assert client.motion(motion["id"])["status"] == "running"
            wait(lambda: t.read()["impedance"]["applied_revision"] == 1)
            assert t.read()["impedance"]["stiffness"][0] == 11
            # A second producer's newer revision must not be overwritten by the old form.
            gain = list(t.read()["impedance"]["stiffness"])
            gain[0] = 12.0
            t.configure_driver_parameters({"impedance.stiffness": gain})
            page.locator("#impedance-stiffness-0").fill("13")
            with page.expect_response(
                lambda r: r.url.endswith("/api/settings") and r.request.method == "POST"
            ) as pending:
                page.locator("#impedance-apply").click()
            assert pending.value.status == 409
            assert t.read()["impedance"]["stiffness"][0] == 12.0
            click(page, "#stop", "stop")
            assert not errors
            page.screenshot(path=str(directory / "impedance-editor.png"), full_page=True)
        finally:
            browser.close()
