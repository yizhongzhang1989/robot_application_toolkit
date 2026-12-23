"""SCARA operator sessions with a nonidentity tool and independent pin checks."""

import numpy as np
import pytest
from robot_application_toolkit.motion_planning import matrix_pose, pose_matrix
from robot_calibration_ros.calibration.scara import observation_descriptor
from robot_calibration_ros.tcp_calibration.sessions import TcpSessions
from scipy.spatial.transform import Rotation

pytest.importorskip("dobot_control.calibration")


def test_m1_metadata_and_tcp(tmp_path):
    descriptor = dict(presentation={"package": "dobot_control"}, services={"control": {}})
    observer = observation_descriptor(descriptor)
    assert observer["services"] == {} and descriptor["services"]
    info = observer["information"]
    assert info["kinematics"] == "m1pro_scara"
    assert info["joint_types"][2] == "prismatic"
    tool = dict(
        position=[0.004, 0.005, -0.014],
        orientation=Rotation.from_euler("z", 0.25).as_quat().tolist(),
    )
    frames = dict(tool=tool, reference=matrix_pose(np.eye(4)))
    params = dict(
        robot_id="m1",
        setup_id="needle",
        tool_id="probe",
        name="test",
        frames=frames,
        joint_names=info["joint_names"],
        binding={"base_frame": info["base_frame"]},
    )
    store = TcpSessions(tmp_path, "sim")
    with pytest.raises(ValueError, match="来源"):
        store.create(**params, scara=dict(reference_z_m=0.025, height_source=""))
    session = store.create(
        **params, scara=dict(reference_z_m=0.025, height_source="simulated fixture")
    )
    tip, pin = np.array([0.015, -0.006, -0.028]), np.array([0.3, 0.12, 0.025])

    def capture(angle, role="fit", error=0):
        flange = np.eye(4)
        flange[:3, :3] = Rotation.from_euler("z", angle).as_matrix()
        flange[:3, 3] = pin - flange[:3, :3] @ tip
        flange[2, 3] += error
        state = dict(
            frames=frames,
            joint_names=info["joint_names"],
            tcp_pose=matrix_pose(flange @ pose_matrix(tool)),
        )
        store.append(
            session["id"],
            before=state,
            after=state,
            role=role,
            binding=params["binding"],
            confirmed=True,
        )

    for angle in [-0.5, 0.1, 0.7]:
        capture(angle)
    result = store.solve(session["id"])
    np.testing.assert_allclose(result["tcp_position_in_flange_m"], tip, atol=1e-10)
    assert result["rank"] == 2 and result["z_from_external_reference"]
    assert result["candidate_tool"]["orientation"] == tool["orientation"]
    with pytest.raises(ValueError, match="腕角"):
        capture(0.1, "validation", 0.002)
    for angle in [-0.8, -0.3, 0.4]:
        capture(angle, "validation", 0.002)
    validation = store.validate(session["id"])
    assert validation["rms_m"] == pytest.approx(0.002)
    assert not validation["physical_accuracy_verified"]
    assert store.solution(session["id"]) == result
