"""A DDS update between reads must never splice two hardware samples into one state."""

import copy
from types import SimpleNamespace

import numpy as np
import pytest


@pytest.mark.parametrize("package,count", [("piper_control", 6), ("nero_control", 7)])
def test_managed_state_uses_one_hardware_snapshot(package, count):
    runtime = pytest.importorskip(package + ".ros2_runtime")
    model = runtime.RobotModel()
    position = [0.0] * count
    sample = dict(
        backend="ros2_control_hardware",
        positions=position,
        velocities=[0.0] * count,
        efforts=[0.0] * count,
        target_positions=position,
        target_velocities=[0.0] * count,
        connected=True,
        enabled=False,
        command_ready=False,
        feedback_age=0.01,
        errors=[],
        ros2_control=dict(armed=False, claimed=False),
    )
    backend = SimpleNamespace(name="ros2_control", read=lambda: copy.deepcopy(sample))
    controller = runtime.ManagedController(backend, model)
    frames = []
    for value in (0.01, 0.02):
        q = [value] * count
        frame = dict(sample, positions=q, target_positions=q, target_velocities=[value] * count)
        if package == "piper_control":
            frame.update(
                actuation_mode="firmware_position",
                firmware_joint_positions=q,
                firmware_position_control={"target_positions": q},
                position_source="motor",
            )
        frames.append(frame)
    reads = []

    def read():
        reads.append(len(reads))
        return copy.deepcopy(frames[min(len(reads) - 1, 1)])

    backend.read = read
    for expected in frames:
        reads.clear()
        frames[0] = expected
        state = controller.state()
        assert len(reads) == 1
        assert state["positions"] == state["target_positions"] == expected["positions"]
        assert state["target_velocities"] == expected["target_velocities"]
        np.testing.assert_allclose(
            state["tcp_pose"]["position"], state["target_tcp_pose"]["position"]
        )
        if package == "piper_control":
            for field in (
                "actuation_mode",
                "firmware_joint_positions",
                "firmware_position_control",
                "position_source",
            ):
                assert state[field] == expected[field]
        assert state["backend"] == "hardware"
        assert not state["ros2_control"]["armed"]
