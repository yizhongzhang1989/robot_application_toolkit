"""In-memory observations, using the public robot toolkit rather than a driver."""

import numpy as np
import pytest
from robot_application_toolkit.motion_planning import matrix_pose
from robot_calibration_ros.tcp_calibration.geometry import (
    fit_fixed_point,
    flange_from_state,
    point_errors,
)
from scipy.spatial.transform import Rotation


def test_pivot_undoes_old_tool_and_keeps_held_out_errors():
    tip = np.array([0.012, -0.007, -0.154])
    pin = np.array([0.4, -0.13, 0.03])
    tool = np.eye(4)
    tool[:3, :3] = Rotation.from_euler("z", 0.3).as_matrix()
    tool[:3, 3] = [0.02, -0.04, 0.1]
    poses = []
    for angles in [[0, 0, 0], [45, 0, 0], [0, -45, 0], [20, 30, 10], [-20, 30, 0]]:
        flange = np.eye(4)
        flange[:3, :3] = Rotation.from_euler("xyz", angles, degrees=True).as_matrix()
        flange[:3, 3] = pin - flange[:3, :3] @ tip
        poses.append(
            flange_from_state(
                {"tcp_pose": matrix_pose(flange @ tool), "frames": {"tool": matrix_pose(tool)}}
            )
        )

    fit = fit_fixed_point(poses[:4])
    np.testing.assert_allclose(fit["tcp_position_in_flange_m"], tip, atol=1e-12)
    np.testing.assert_allclose(fit["reference_position_in_base_m"], pin, atol=1e-12)
    poses[-1][0, 3] += 0.005
    report = point_errors(
        poses[4:], fit["tcp_position_in_flange_m"], fit["reference_position_in_base_m"]
    )
    assert report["max_m"] == pytest.approx(0.005)
    # A noisy fit is reported, never silently pruned or marked accepted.
    noisy = fit_fixed_point(poses)
    assert noisy["max_m"] > 0.001 and noisy["sample_count"] == len(poses)
    assert "passed" not in noisy


@pytest.mark.parametrize(
    "angles",
    [[[0, 0, z] for z in range(0, 180, 45)], [[0, 0, 0], [0.1, 0, 0], [0, 0.1, 0], [0, 0, 0.1]]],
)
def test_pivot_rejects_single_axis_and_weak_excitation(angles):
    poses = np.tile(np.eye(4), (4, 1, 1))
    poses[:, :3, :3] = Rotation.from_euler("xyz", angles, degrees=True).as_matrix()
    with pytest.raises(ValueError, match="不可唯一|姿态变化不足"):
        fit_fixed_point(poses)
