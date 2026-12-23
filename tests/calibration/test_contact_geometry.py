import copy
from pathlib import Path

import cv2
import numpy as np
import pytest
from industry_cv import (
    bounded_camera_correction,
    estimate_board_pose,
    filter_board_observation,
    pose_scatter,
    track_patch_translation,
)
from robot_calibration import (
    CameraCalibration,
    assess_spring_contact_tip,
    contact_axis_target,
    fit_spring_contact_tip,
)

TOOLKIT = Path(__file__).resolve().parents[2] / "third_party/camera_calibration_toolkit"


@pytest.mark.parametrize(
    "kind,parameters",
    [
        ("standard_chessboard", {"width": 5, "height": 4, "square_size": 0.02}),
        ("charuco_board", {"width": 5, "height": 4, "square_size": 0.02, "marker_size": 0.01}),
        ("grid_board", {"width": 3, "height": 2, "marker_size": 0.02, "marker_spacing": 0.005}),
    ],
)
def test_pose_and_mask_keep_native_identity_for_every_pattern(kind, parameters):
    calibration = CameraCalibration(TOOLKIT, {"pattern_id": kind, "parameters": parameters})
    points = np.array([v["board_point_m"] for v in calibration.ordered_corners()["corners"]])
    k = np.array([[800.0, 0, 320], [0, 800, 240], [0, 0, 1]])
    r, t = np.array([0.2, -0.3, 0.1]), np.array([-0.04, -0.03, 0.4])
    pixels = cv2.projectPoints(points, r, t, k, np.zeros(5))[0].reshape(-1, 2)
    observation = {
        "found": True,
        "count": len(points),
        "corner_indices": list(range(len(points))),
        "object_points_m": points.tolist(),
        "image_points": pixels.tolist(),
        "image_size": [640, 480],
    }
    before = copy.deepcopy(observation)
    mask = np.full((480, 640), 255, np.uint8)
    x, y = np.rint(pixels[3]).astype(int)
    mask[y, x] = 0
    filtered = filter_board_observation(observation, mask)
    assert 3 not in filtered["corner_indices"] and filtered["excluded_corner_indices"] == [3]
    assert observation == before
    result = estimate_board_pose(filtered, k, np.zeros(5))
    pose = np.asarray(result["board_to_camera"])
    np.testing.assert_allclose(pose[:3, 3], t, atol=1e-8)
    np.testing.assert_allclose(pose[:3, :3], cv2.Rodrigues(r)[0], atol=1e-8)
    assert result["reprojection_rms_px"] < 1e-5


def test_correction_respects_mount_and_physical_frame_composition():
    current, desired, mount = [np.eye(4) for _ in range(3)]
    current[:3, 3] = [0.1, 0.02, 0.5]
    desired[:3, 3] = [0.08, 0.01, 0.45]
    desired[:3, :3] = cv2.Rodrigues(np.array([0.03, -0.05, 0.01]))[0]
    mount[:3, :3] = cv2.Rodrigues(np.array([0.4, 0.1, -0.2]))[0]
    mount[:3, 3] = [0.12, 0.03, 0.07]
    result = bounded_camera_correction(
        current, desired, mount, translation_limit_m=1, rotation_limit_rad=1
    )
    delta = np.asarray(result["tcp_delta"])
    np.testing.assert_allclose(np.linalg.inv(delta @ mount) @ mount @ current, desired, atol=1e-10)
    clipped = bounded_camera_correction(
        current, desired, mount, translation_limit_m=0.001, rotation_limit_rad=0.002
    )
    limited = np.asarray(clipped["tcp_delta"])
    assert np.linalg.norm(limited[:3, 3]) <= 0.001000001
    assert np.linalg.norm(cv2.Rodrigues(limited[:3, :3])[0]) <= 0.002000001


def test_tilted_axis_intersection_preserves_gap_and_hits_target():
    pose = np.eye(4)
    pose[2, 3] = 0.2
    axis = np.array([0.3, 0, np.sqrt(1 - 0.3**2)])
    tip, target = np.array([0.01, -0.02, 0.15]), np.array([0.04, 0.02, 0])
    result = contact_axis_target(pose, tip, axis, target)
    translated = tip + result["translation_camera_m"]
    np.testing.assert_allclose(
        translated + result["axial_gap_m"] * axis, pose[:3, :3] @ target + pose[:3, 3]
    )
    with pytest.raises(ValueError, match="parallel"):
        contact_axis_target(pose, tip, [1, 0, 0], target)


def visits(prefix="fit", radius=0.003, noise=0):
    rng = np.random.default_rng(16)
    tip, scale = np.array([0.0, 0.01, 0.12]), 0.0003
    records = []
    for i in range(12):
        n = np.r_[rng.uniform(-0.7, 0.7, 2), -1.0]
        n /= np.linalg.norm(n)
        records.append(
            {
                "id": f"{prefix}-{i}",
                "planes": [
                    {
                        "normal_camera": n.tolist(),
                        "compression_px": c,
                        "offset_m": float(
                            n @ tip
                            - radius * np.sqrt(1 - n[2] ** 2)
                            - c * scale * n[2]
                            + noise * np.sin(i)
                        ),
                    }
                    for c in (2.0, 4.0, 6.0)
                ],
            }
        )
    return records, tip, scale


@pytest.mark.parametrize("model,radius", [("point", 0), ("circular_lip", 0.003)])
def test_contact_fit_recovers_geometry_and_validation_does_not_refit(model, radius):
    records, tip, scale = visits(radius=radius)
    fitted = fit_spring_contact_tip(records, contact_axis_camera=[0, 0, 1], contact_model=model)
    np.testing.assert_allclose(fitted["tip_camera_m"], tip, atol=1e-10)
    assert fitted["spring_travel_m_per_px"] == pytest.approx(scale, abs=1e-10)
    assert fitted["lip_radius_m"] == pytest.approx(radius, abs=1e-10)
    held, _, _ = visits("validation", radius=radius)
    for visit in held:
        for plane in visit["planes"]:
            plane["offset_m"] += 0.001
    result = assess_spring_contact_tip(fitted, held)
    assert result["visit_weighted_plane_rms_m"] == pytest.approx(0.001)
    with pytest.raises(ValueError, match="separate"):
        assess_spring_contact_tip(fitted, records)


def test_duplicate_frames_do_not_strengthen_contact_or_axis_plane_prior():
    records, _, _ = visits(noise=0.0001)
    prior = {"normal_camera": [1, 0, 0], "sigma_m": 0.0002, "contact_sigma_m": 0.0003}
    args = {
        "contact_axis_camera": [0, 0, 1],
        "contact_model": "circular_lip",
        "axis_plane_constraint": prior,
    }
    first = fit_spring_contact_tip(records, **args)
    duplicated = copy.deepcopy(records)
    for visit in duplicated:
        visit["planes"] *= 4
    second = fit_spring_contact_tip(duplicated, **args)
    for key in ["tip_camera_m", "cluster_parameter_covariance", "axis_plane_parameter_covariance"]:
        np.testing.assert_allclose(first[key], second[key], atol=1e-15, rtol=1e-9)
    assert second["axis_plane_constraint"]["independent_measurement_count"] == 1
    for visit in records:
        for plane in visit["planes"]:
            plane["normal_camera"] = [0, 0, -1]
    with pytest.raises(ValueError, match="do not constrain"):
        fit_spring_contact_tip(records, **args)


def test_patch_translation_and_ambiguity_evidence_are_image_only():
    reference = np.random.default_rng(1).integers(0, 256, (100, 120), dtype=np.uint8)
    image = np.roll(np.roll(reference, 2, axis=0), -3, axis=1)
    result = track_patch_translation(reference, image, [40, 35, 75, 65], [-7, -7, 7, 7])
    np.testing.assert_allclose(result["translation_px"], [-3, 2], atol=0.05)
    assert result["score"] > 0.99 and result["peak_gap"] > 0.5 and not result["at_search_boundary"]
    edge = track_patch_translation(reference, image, [40, 35, 75, 65], [-3, -7, 7, 7])
    assert edge["at_search_boundary"]
    with pytest.raises(ValueError, match="texture"):
        track_patch_translation(reference * 0, image, [40, 35, 75, 65], [-3, -7, 7, 7])


def test_pose_scatter_keeps_all_observed_poses():
    transforms = [np.eye(4) for _ in range(3)]
    transforms[1][0, 3] = 0.001
    transforms[2][0, 3] = 0.005
    result = pose_scatter(transforms)
    assert result["count"] == 3 and result["translation_pairwise_max_m"] == pytest.approx(0.005)
