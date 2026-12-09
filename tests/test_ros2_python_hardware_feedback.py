"""Reject wrong device identity and malformed feedback in the actual C++ plugin."""

import json
import os
import signal
import subprocess
import time
import uuid
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

pytestmark = pytest.mark.skipif(
    os.environ.get("ROBOT_TEST_STANDARD_CONTROL") != "1",
    reason="Explicit isolated DDS integration required",
)


def feedback():
    return dict(
        joint_names=["first", "second"],
        positions=[0.1, 0.2],
        velocities=[0.0, 0.0],
        efforts=[0.0, 0.0],
        connected=True,
        feedback_age=0.001,
        errors=[],
    )


def replace_feedback(directory, state):
    temporary = directory / "incoming.json"
    temporary.write_text(json.dumps(state))
    temporary.replace(directory / "feedback.json")


def wait(check):
    deadline = time.monotonic() + 8.0
    while time.monotonic() < deadline:
        result = check()
        if result:
            return result
        time.sleep(0.02)
    pytest.fail("Expected hardware state did not arrive")


@pytest.fixture
def manager(tmp_path):
    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
    assert int(os.environ["ROS_DOMAIN_ID"]) not in (0, 42)
    namespace = "/feedback_test_" + uuid.uuid4().hex[:8]
    root = ET.Element("robot", name="feedback_test")
    ET.SubElement(root, "link", name="base")
    system = ET.SubElement(root, "ros2_control", name="fixture", type="system")
    hardware = ET.SubElement(system, "hardware")
    ET.SubElement(hardware, "plugin").text = "robot_python_hardware/System"
    parameters = dict(
        namespace=namespace,
        backend_module="python_hardware_fixture",
        backend_config=json.dumps(dict(directory=str(tmp_path))),
        python_paths=json.dumps([str(Path(__file__).parent / "fixtures")]),
    )
    for key, value in parameters.items():
        ET.SubElement(hardware, "param", name=key).text = value
    for name in feedback()["joint_names"]:
        joint = ET.SubElement(system, "joint", name=name)
        command = ET.SubElement(joint, "command_interface", name="position")
        ET.SubElement(command, "param", name="min").text = "-1"
        ET.SubElement(command, "param", name="max").text = "1"
        for interface in ("position", "velocity", "effort"):
            ET.SubElement(joint, "state_interface", name=interface)
    params = tmp_path / "parameters.yaml"
    params.write_text(
        yaml.safe_dump(
            {
                "/**": {
                    "ros__parameters": dict(
                        update_rate=200, robot_description=ET.tostring(root, encoding="unicode")
                    )
                }
            }
        )
    )
    processes = []

    def start(state):
        replace_feedback(tmp_path, state)
        with (tmp_path / "manager.log").open("w") as log:
            process = subprocess.Popen(
                [
                    "ros2",
                    "run",
                    "controller_manager",
                    "ros2_control_node",
                    "--ros-args",
                    "-r",
                    "__ns:=" + namespace,
                    "--params-file",
                    str(params),
                ],
                cwd=tmp_path,
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        processes.append(process)
        return process, namespace, tmp_path

    yield start
    for process in processes:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=8.0)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=3.0)
                pytest.fail("controller_manager did not exit cleanly")


@pytest.mark.parametrize("names", [["second", "first"], ["first"], ["first", "first"]])
def test_wrong_device_identity_prevents_startup(manager, names):
    process, _, directory = manager(dict(feedback(), joint_names=names))
    assert process.wait(timeout=10.0) != 0
    assert "Hardware joint identity" in (directory / "manager.log").read_text()
    assert (directory / "operations").read_text().splitlines() == ["close"]


@pytest.mark.parametrize(
    "broken",
    [
        dict(joint_names=["second", "first"]),
        dict(positions=[0.9]),
        dict(velocities=[float("nan"), 0.0]),
        dict(feedback_age=-0.01),
        dict(feedback_age=float("inf")),
        dict(errors="malformed"),
    ],
)
def test_invalid_live_sample_closes_gate_and_never_partially_updates_pose(manager, broken):
    from robot_application_toolkit.ros2_control import Ros2ControlTransport

    process, namespace, directory = manager(feedback())
    transport = Ros2ControlTransport(namespace)
    try:
        wait(lambda: transport.read().get("connected"))
        assert not transport.read()["enabled"]
        transport.set_enabled(True)
        wait(lambda: transport.read().get("command_ready"))
        replace_feedback(directory, {**feedback(), "positions": [0.8, 0.9], **broken})
        state = wait(lambda: (s if (s := transport.read()).get("errors") else None))
        assert not state["connected"] and not state["command_ready"]
        assert state["positions"] == feedback()["positions"]
        assert "stop" in (directory / "operations").read_text().splitlines()
        replace_feedback(directory, feedback())
        wait(lambda: transport.read().get("connected"))
        assert transport.read()["errors"] and not transport.read()["command_ready"]
        assert "command" not in (directory / "operations").read_text().splitlines()
        transport.set_enabled(True)
        wait(lambda: transport.read().get("command_ready"))
        assert not transport.read()["errors"]
        assert process.poll() is None
    finally:
        transport.close()


def test_slow_enable_does_not_burst_output_during_manager_catch_up(manager):
    from robot_application_toolkit.ros2_control import Ros2ControlTransport

    process, namespace, directory = manager(dict(feedback(), enable_delay=0.08))
    transport = Ros2ControlTransport(namespace)
    try:
        wait(lambda: transport.read().get("connected"))
        transport.set_enabled(True)
        time.sleep(0.2)
        transport.hold()
        stamps = [float(line) for line in (directory / "output-times").read_text().splitlines()]
        assert len(stamps) >= 15
        assert min(b - a for a, b in zip(stamps, stamps[1:])) >= 0.0048
        assert process.poll() is None
    finally:
        transport.close()
