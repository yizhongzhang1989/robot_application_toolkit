"""Named TCP changes, flange defaults and guards shared by both robot models."""

import copy
import importlib

import numpy as np
import pytest
from robot_application_toolkit.tcp_configuration import TcpConfiguration, require_stationary
from scipy.spatial.transform import Rotation

TOOL = dict(
    position=[0.02, -0.01, 0.14],
    orientation=Rotation.from_euler("xyz", [0.1, 0.2, -0.3]).as_quat().tolist(),
)


def test_configuration_rejects_bad_names_frames_offsets_and_immutable_flange():
    for value in (
        dict(active="missing"),
        dict(mount_frame="wrong"),
        dict(definitions={"../tip": TOOL}),
        dict(definitions={"flange": TOOL}),
        dict(definitions={"tip": dict(position=[0, 0, float("nan")], orientation=[0, 0, 0, 1])}),
        dict(definitions={"tip": dict(position=[0, 0, 2], orientation=[0, 0, 0, 1])}),
        dict(definitions={"tip": dict(position=[0, 0, 0], orientation=[0, 0, 0, 0])}),
        dict(definitions={"tool" + str(i): TOOL for i in range(32)}),
    ):
        with pytest.raises(ValueError):
            TcpConfiguration("link6", value)
    config = TcpConfiguration("link6", dict(definitions={"tip": TOOL}))
    assert config.active == "flange"
    selected = config.changed(tcp={"active": "tip"})
    assert config.active == "flange" and selected.active == "tip"
    selected.snapshot()["definitions"]["tip"]["position"][0] = 123
    np.testing.assert_allclose(
        selected.snapshot()["definitions"]["tip"]["position"], TOOL["position"]
    )
    np.testing.assert_allclose(
        selected.snapshot()["definitions"]["tip"]["orientation"], TOOL["orientation"], atol=1e-15
    )
    assert selected.changed(tcp={"active": "flange"}).matrix().tolist() == np.eye(4).tolist()


@pytest.mark.parametrize(
    "bad",
    [
        {"connected": False},
        {"feedback_age": 0.2},
        {"errors": ["fault"]},
        {"velocities": [0.021]},
        {"velocities": [float("nan")]},
        {"velocities": []},
        {"operation": {"active": True}},
        {"physical_teach": {"active": True}},
        {"ros2_control": {"claimed": True}},
        {"ros2_control": {"stopping": True}},
    ],
)
def test_stationary_gate(bad):
    state = dict(connected=True, feedback_age=0, velocities=[0] * 6, errors=[])
    require_stationary(state)
    with pytest.raises(RuntimeError):
        require_stationary(dict(state, **bad))


@pytest.mark.parametrize("brand,mount", [("piper_control", "link6"), ("nero_control", "link7")])
def test_controller_switch_is_atomic_and_does_not_command_joints(brand, mount):
    model_module = importlib.import_module(brand + ".model")
    model = model_module.RobotModel()
    configured_model = model_module.RobotModel(
        tcp_config=dict(mount_frame=mount, definitions={"tip": TOOL}, active="tip")
    )
    np.testing.assert_allclose(configured_model.tool_transform, model_module.matrix_from_pose(TOOL))
    with pytest.raises(ValueError):
        model_module.RobotModel(tcp_config={"mount_frame": "wrong"})
    with pytest.raises(ValueError):
        model_module.RobotModel(tcp_config={}, tcp_offset=[0, 0, 0.1])
    if brand == "piper_control":
        assert model.end_effector == "gripper" and model.urdf_path.name == "gripper.urdf"
    Controller = importlib.import_module(brand + ".controller").RobotController
    Backend = importlib.import_module(brand + ".backends.simulation").SimulationBackend
    backend = Backend(model)
    controller = Controller(backend, model)
    try:
        q = np.array(
            [0.2, 0.9, -1.2, 0.2, -0.5, 0.4]
            if brand == "piper_control"
            else [0.2, -0.6, 0.1, 1.7, 0.2, -0.2, 0.1]
        )
        np.testing.assert_allclose(model.forward(q), model.frames(q)[mount], atol=1e-12)
        nominal = model.urdf_path.read_bytes()
        original = copy.deepcopy(controller.state())
        config = dict(mount_frame=mount, definitions={"tip": TOOL}, active="tip")
        revision = controller.frames()["revision"]
        controller.configure_frames(tcp=config, revision=revision)
        expected = model_module.matrix_from_pose(TOOL)
        np.testing.assert_allclose(model.forward(q), model.frames(q)[mount] @ expected, atol=1e-12)
        np.testing.assert_allclose(
            model.forward(model.inverse(model.forward(q), q)), model.forward(q), atol=1e-7
        )
        numerical = np.empty((6, len(q)))
        for i in range(len(q)):
            delta = np.eye(len(q))[i] * 1e-6
            a, b = model.forward(q - delta), model.forward(q + delta)
            numerical[:3, i] = (b[:3, 3] - a[:3, 3]) / 2e-6
            numerical[3:, i] = Rotation.from_matrix(b[:3, :3] @ a[:3, :3].T).as_rotvec() / 2e-6
        np.testing.assert_allclose(model.jacobian(q), numerical, atol=1e-7)
        after = controller.state()
        assert after["positions"] == original["positions"]
        assert after["target_positions"] == original["target_positions"]
        assert after["enabled"] == original["enabled"]
        assert model.urdf_path.read_bytes() == nominal
        frames = controller.frames()
        epoch = controller._epoch
        with pytest.raises(RuntimeError, match="revision"):
            controller.configure_frames(tcp={"active": "flange"}, revision=revision)
        assert controller.frames() == frames and controller._epoch == epoch
        with pytest.raises(ValueError):
            controller.configure_frames(
                tcp={"active": "missing"}, reference=TOOL, revision=frames["revision"]
            )
        assert controller.frames() == frames
        controller._plan = object()
        with pytest.raises(RuntimeError):
            controller.configure_frames(tcp={"active": "flange"}, revision=frames["revision"])
        controller._plan = None
        controller.configure_frames(tcp={"active": "flange"}, revision=frames["revision"])
        np.testing.assert_allclose(model.forward(q), model.frames(q)[mount], atol=1e-12)
        assert controller._epoch == epoch + 1
    finally:
        controller._plan = None
        controller.close()
