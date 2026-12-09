"""Independent optical poses expose joint-zero errors, without invoking hardware."""

import xml.etree.ElementTree as ET

import numpy as np
import pytest
from robot_application_toolkit.kinematic_calibration import (
    UrdfChain,
    identify_kinematics,
    transform,
)


@pytest.fixture
def chain(tmp_path):
    root = ET.Element("robot", name="test_arm")
    for i, (xyz, rpy) in enumerate(
        [
            ("0 0 .1", "0 0 0"),
            ("0 0 .04", "1.57 0 0"),
            (".28 0 0", "0 0 0"),
            (".25 0 0", "0 0 .1"),
            (".08 0 0", "-1.57 0 0"),
            ("0 .04 0", "1.57 0 0"),
        ]
    ):
        joint = ET.SubElement(root, "joint", name=f"j{i}", type="revolute")
        ET.SubElement(joint, "parent", link=f"link{i}")
        ET.SubElement(joint, "child", link=f"link{i + 1}")
        ET.SubElement(joint, "origin", xyz=xyz, rpy=rpy)
        ET.SubElement(joint, "axis", xyz="0 0 1")
        ET.SubElement(joint, "limit", lower="-3", upper="3", effort="1", velocity="1")
    path = tmp_path / "nominal.urdf"
    ET.ElementTree(root).write(path)
    return UrdfChain(path, base_link="link0", tip_link="link6")


def test_identification_improves_heldout_pose_and_export_preserves_fk(chain, tmp_path):
    rng = np.random.default_rng(42)
    joints = rng.uniform(-0.9, 0.9, (48, 6))
    parameters = chain.parameters()
    errors = [0.018, -0.024, 0.012, -0.015]
    camera = transform([0.025, 0.03, 0.08, 0.2, -0.1, 0.05])
    board = transform([0.45, 0.1, 0.05, 0.3, 0.1, -0.2])
    optical = (
        np.linalg.inv(chain.forward(joints, parameters=parameters, corrections=errors) @ camera)
        @ board
    )
    splits = ["validation" if i % 6 == 0 else "fit" for i in range(len(joints))]
    result = identify_kinematics(
        chain, joints, optical, splits, camera_to_tip=camera, board_to_base=board
    )
    assert result["validation_improved"]
    assert not result["physical_accuracy_verified"]
    assert (
        result["corrected"]["validation"]["score_m"]
        < result["baseline"]["validation"]["score_m"] * 0.1
    )
    assert result["observable_rank"] > 0
    path = tmp_path / "corrected.urdf"
    chain.export(path, result["parameters"], result["corrections"])
    corrected = UrdfChain(path, base_link="link0", tip_link="link6")
    np.testing.assert_allclose(
        corrected.forward(joints),
        chain.forward(joints, parameters=result["parameters"], corrections=result["corrections"]),
        atol=1e-12,
    )
    assert chain.sha256 != corrected.sha256
    with pytest.raises(ValueError, match="already exists"):
        chain.export(path, [], [])


def test_validation_views_do_not_affect_fitted_parameters(chain):
    rng = np.random.default_rng(6)
    joints = rng.uniform(-1, 1, (24, 6))
    camera, board = transform([0, 0, 0.1, 0, 0, 0]), transform([0.4, 0.1, 0, 0, 0, 0])
    optical = np.linalg.inv(chain.forward(joints) @ camera) @ board
    splits = ["fit"] * 18 + ["validation"] * 6
    first = identify_kinematics(
        chain, joints, optical, splits, camera_to_tip=camera, board_to_base=board
    )
    optical[18:, 0, 3] += 0.04
    second = identify_kinematics(
        chain, joints, optical, splits, camera_to_tip=camera, board_to_base=board
    )
    np.testing.assert_allclose(first["corrections"], second["corrections"], atol=1e-12)
    assert second["corrected"]["validation"]["position_rms_m"] > 0.02
    assert not second["validation_improved"]
