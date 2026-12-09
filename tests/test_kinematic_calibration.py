"""Independent optical poses expose joint-zero errors, without invoking hardware."""

import json
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from robot_application_toolkit.kinematic_calibration import (
    UrdfChain,
    evaluate_kinematics,
    identify_kinematics,
    transform,
)
from robot_application_toolkit.model_calibration import load_instance_calibration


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
    result["provenance"] = dict(view_ids=["training-view"], source_hashes=["training-hash"])
    new_joints = rng.uniform(-0.9, 0.9, (8, 6))
    new_optical = (
        np.linalg.inv(chain.forward(new_joints, parameters=parameters, corrections=errors) @ camera)
        @ board
    )
    identity = dict(
        view_ids=[f"new-view-{i}" for i in range(8)],
        source_hashes=[f"new-hash-{i}" for i in range(8)],
    )
    checked = evaluate_kinematics(chain, result, new_joints, new_optical, **identity)
    assert checked["accepted"] and checked["refitted"] is False
    assert checked["corrected"]["score_m"] < checked["baseline"]["score_m"] * 0.1
    bundle = dict(
        schema_version=1,
        robot_instance_id="test_arm",
        identification=result,
        independent_validation=checked,
    )
    bundle_file = tmp_path / "instance.json"
    bundle_file.write_text(json.dumps(bundle))
    descriptor, raw = load_instance_calibration(chain.path, bundle_file, instance_id="test_arm")
    installed = UrdfChain(raw, base_link=chain.base_link, tip_link=chain.tip_link)
    assert descriptor["model_sha256"] == installed.sha256
    np.testing.assert_allclose(installed.forward(joints), corrected.forward(joints), atol=1e-12)
    with pytest.raises(ValueError, match="instance identity"):
        load_instance_calibration(chain.path, bundle_file, instance_id="another_arm")
    bundle["identification"]["corrections"][0] += 0.01
    bundle_file.write_text(json.dumps(bundle))
    with pytest.raises(ValueError, match="frozen independent"):
        load_instance_calibration(chain.path, bundle_file, instance_id="test_arm")
    bundle["identification"]["corrections"][0] -= 0.01
    displaced = new_optical.copy()
    displaced[:, 0, 3] += 0.05
    rejected = evaluate_kinematics(chain, result, new_joints, displaced, **identity)
    assert rejected["corrected"]["position_rms_m"] > 0.03
    assert not rejected["accepted"]  # Frozen board/camera poses cannot absorb a new error.
    identity["source_hashes"][0] = "training-hash"
    with pytest.raises(ValueError, match="disjoint"):
        evaluate_kinematics(chain, result, new_joints, new_optical, **identity)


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
