import numpy as np
import pytest
from robot_application_toolkit.tcp_calibration import (
    fit_fixed_point,
    flange_from_state,
    point_errors,
    pose_matrix,
)
from scipy.spatial.transform import Rotation


def poses(seed=7, count=18, noise=0):
    rng = np.random.default_rng(seed)
    point, reference = np.array([0.032, -0.015, 0.173]), np.array([0.45, 0.1, 0.2])
    rotation = Rotation.from_euler("xyz", rng.uniform(-0.7, 0.7, (count, 3))).as_matrix()
    matrices = np.tile(np.eye(4), (count, 1, 1))
    matrices[:, :3, :3] = rotation
    matrices[:, :3, 3] = reference - rotation @ point + rng.normal(0, noise, (count, 3))
    return matrices, point, reference


def test_recovers_point_and_reference_with_independent_holdout():
    matrices, point, reference = poses()
    result = fit_fixed_point(matrices)
    np.testing.assert_allclose(result["tcp_position_in_flange_m"], point, atol=1e-12)
    np.testing.assert_allclose(result["reference_position_in_base_m"], reference, atol=1e-12)
    assert result["rank"] == 3 and not result["orientation_calibrated"]
    assert point_errors(poses(seed=13)[0], point, reference)["max_m"] < 1e-12


def test_noise_and_outlier_are_reported_without_dropping_data():
    matrices, point, _ = poses(noise=0.0001)
    result = fit_fixed_point(matrices)
    assert np.linalg.norm(np.array(result["tcp_position_in_flange_m"]) - point) < 0.0003
    matrices[-1, 0, 3] += 0.03
    result = fit_fixed_point(matrices)
    assert result["sample_count"] == len(matrices)
    assert result["max_m"] > 0.02 and len(result["errors_m"]) == len(matrices)


@pytest.mark.parametrize("kind", ["scara", "identical", "near_single_axis", "tiny"])
def test_unobservable_or_weak_motion_is_rejected(kind):
    matrices, point, reference = poses()
    angles = np.zeros((len(matrices), 3))
    if kind != "identical":
        angles[:, 2] = np.linspace(-1, 1, len(matrices))
    if kind == "near_single_axis":
        angles[:, 0] = np.sin(np.arange(len(matrices))) * 1e-5
    if kind == "tiny":
        angles = np.random.default_rng(42).normal(0, 0.001, angles.shape)
    matrices[:, :3, :3] = Rotation.from_euler("xyz", angles).as_matrix()
    matrices[:, :3, 3] = reference - matrices[:, :3, :3] @ point
    with pytest.raises(ValueError, match="不可唯一|近退化"):
        fit_fixed_point(matrices)


def test_configured_tool_rotation_and_translation_are_removed_reference_is_not():
    flange = poses()[0][0]
    tool = dict(
        position=[0.1, 0.02, -0.03],
        orientation=Rotation.from_euler("xyz", [0.2, 0.3, 0.4]).as_quat().tolist(),
    )
    tcp = flange @ pose_matrix(tool)
    state = dict(
        tcp_pose=dict(
            position=tcp[:3, 3].tolist(),
            orientation=Rotation.from_matrix(tcp[:3, :3]).as_quat().tolist(),
        ),
        frames=dict(tool=tool, reference=dict(position=[1, 2, 3], orientation=[0, 0, 1, 0])),
    )
    np.testing.assert_allclose(flange_from_state(state), flange, atol=1e-12)


@pytest.mark.parametrize("bad", ["nan", "reflection", "scale", "bottom"])
def test_invalid_transforms_rejected(bad):
    matrices = poses()[0]
    if bad == "nan":
        matrices[0, 0, 3] = np.nan
    if bad == "reflection":
        matrices[0, :3, 0] *= -1
    if bad == "scale":
        matrices[0, :3, :3] *= 2
    if bad == "bottom":
        matrices[0, 3, 0] = 0.2
    with pytest.raises(ValueError):
        fit_fixed_point(matrices)


@pytest.mark.parametrize("state", [{}, {"tcp_pose": None}, {"tcp_pose": {}, "frames": None}])
def test_missing_feedback_is_a_reportable_error(state):
    with pytest.raises(ValueError):
        flange_from_state(state)
