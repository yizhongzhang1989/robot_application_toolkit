"""Region proposals use measured surrounding corners, never target identity as evidence."""

import copy
import json
from pathlib import Path

import cv2
import numpy as np
import pytest
from robot_calibration import CameraCalibration

TOOLKIT = Path(__file__).resolve().parents[2] / "third_party/camera_calibration_toolkit"


@pytest.fixture
def scene(monkeypatch):
    calibration = CameraCalibration(
        TOOLKIT,
        {
            "pattern_id": "grid_board",
            "parameters": {"width": 3, "height": 3, "marker_size": 0.02, "marker_spacing": 0.005},
        },
    )
    points = np.array([c["board_point_m"] for c in calibration.ordered_corners()["corners"]])
    k = np.array([[800.0, 0, 320], [0, 800, 240], [0, 0, 1]])
    d = np.array([-0.1, 0.03, 0.001, -0.002, 0.0])
    pixels = cv2.projectPoints(
        points, np.array([0.2, -0.3, 0.1]), np.array([-0.04, -0.03, 0.4]), k, d
    )[0].reshape(-1, 2)
    observation = {
        "found": True,
        "count": len(points),
        "pattern_sha256": calibration.pattern_sha256,
        "image_size": [640, 480],
        "corner_indices": list(range(len(points))),
        "object_points_m": points.tolist(),
        "image_points": pixels.tolist(),
    }
    image = np.full((480, 640), 255, np.uint8)

    def observe(actual):
        assert actual is image  # Observations must be made from this call's image.
        return observation

    monkeypatch.setattr(calibration, "observe", observe)

    def propose(**kwargs):
        return calibration.propose_marker_region(
            image,
            kwargs.pop("marker_id", 4),
            k,
            d,
            minimum_corners=kwargs.pop("minimum_corners", 12),
            maximum_reprojection_rms_px=kwargs.pop("maximum_reprojection_rms_px", 0.5),
            **kwargs,
        )

    return calibration, image, observation, pixels, propose


def test_visible_target_corners_are_excluded_from_fit_without_mutating_input(scene):
    _, _, observation, pixels, propose = scene
    for i in range(16, 20):
        observation["image_points"][i][0] += 20
    before = copy.deepcopy(observation)
    result = propose()
    np.testing.assert_allclose(result["region_corners_px"], pixels[16:20], atol=1e-5)
    assert result["excluded_target_corner_indices"] == [16, 17, 18, 19]
    assert set(result["source_corner_indices"]) == set(range(36)) - set(range(16, 20))
    assert result["board_pose"]["reprojection_rms_px"] < 1e-5
    assert observation == before and result["board_observation"] == before
    assert not result["target_identity_decoded"] and not result["boundary_detected"]
    assert not result["calibration_corners_accepted"] and not result["motion_authorized"]
    json.dumps(result)


def test_missing_target_can_be_proposed_but_blank_pixels_never_decode_it(scene):
    calibration, image, observation, pixels, propose = scene
    for key in ["corner_indices", "object_points_m", "image_points"]:
        observation[key] = observation[key][:16] + observation[key][20:]
    observation["count"] -= 4
    result = propose()
    np.testing.assert_allclose(result["region_corners_px"], pixels[16:20], atol=1e-5)
    assert not calibration.decode_marker_region(image, result["region_corners_px"])["found"]


def test_outlier_cannot_be_silently_removed_to_make_pose_pass(scene):
    _, _, observation, _, propose = scene
    observation["image_points"][0][0] += 20
    with pytest.raises(ValueError, match="reprojection RMS"):
        propose()


def test_corner_minimum_is_applied_after_excluding_the_target(scene):
    with pytest.raises(ValueError, match="insufficient board corners"):
        scene[-1](minimum_corners=33)


@pytest.mark.parametrize(
    "bad",
    [
        "pattern",
        "size",
        "duplicate",
        "geometry",
        "count",
        "nan",
        "outside",
        "boolean_id",
        "missing",
    ],
)
def test_inconsistent_native_observations_are_rejected(scene, bad):
    _, _, observation, _, propose = scene
    if bad == "pattern":
        observation["pattern_sha256"] = "other"
    elif bad == "size":
        observation["image_size"][0] += 1
    elif bad == "duplicate":
        observation["corner_indices"][0] = 1
    elif bad == "geometry":
        observation["object_points_m"][0][0] += 0.001
    elif bad == "count":
        observation["count"] -= 1
    elif bad == "nan":
        observation["image_points"][0][0] = float("nan")
    elif bad == "outside":
        observation["image_points"][0][0] = 640
    elif bad == "boolean_id":
        observation["corner_indices"][0] = False
    else:
        observation["found"] = False
    with pytest.raises(ValueError, match="native"):
        propose()


@pytest.mark.parametrize("marker_id", [-1, 9, True, 4.0])
def test_requested_id_must_belong_to_native_board(scene, marker_id):
    with pytest.raises(ValueError, match="marker ID"):
        scene[-1](marker_id=marker_id)


@pytest.mark.parametrize("limit", [0, -1, float("nan"), float("inf"), True])
def test_explicit_fit_limit_must_be_finite_positive(scene, limit):
    with pytest.raises(ValueError, match="explicit positive"):
        scene[-1](maximum_reprojection_rms_px=limit)


def test_target_outside_image_is_rejected_even_if_other_corners_fit(scene):
    _, _, observation, _, propose = scene
    # Shift the observed left two columns right; the unobserved rightmost
    # marker then projects outside the image. The fit itself remains exact.
    keep = [i for i in range(36) if i // 4 % 3 != 2]
    for key in ["corner_indices", "object_points_m", "image_points"]:
        observation[key] = [observation[key][i] for i in keep]
    observation["count"] = len(keep)
    for p in observation["image_points"]:
        p[0] += 280
    with pytest.raises(ValueError, match="region.*inside image"):
        propose(marker_id=2, maximum_reprojection_rms_px=1)


@pytest.mark.parametrize("border_bits", [1, 2])
@pytest.mark.parametrize("dictionary_id", [cv2.aruco.DICT_6X6_250, cv2.aruco.DICT_APRILTAG_36h11])
def test_actual_board_detection_supplies_the_proposal(border_bits, dictionary_id):
    calibration = CameraCalibration(
        TOOLKIT,
        {
            "pattern_id": "grid_board",
            "parameters": {
                "width": 3,
                "height": 3,
                "marker_size": 0.02,
                "marker_spacing": 0.005,
                "dictionary_id": dictionary_id,
                "border_bits": border_bits,
            },
        },
    )
    image = calibration.pattern.grid_board.generateImage(
        (700, 700), marginSize=70, borderBits=border_bits
    )
    k = np.array([[800.0, 0, 350], [0, 800, 350], [0, 0, 1]])
    result = calibration.propose_marker_region(
        image, 4, k, np.zeros(5), minimum_corners=24, maximum_reprojection_rms_px=1
    )
    decoded = calibration.decode_marker_region(image, result["region_corners_px"])
    assert decoded["found"] and decoded["decoded_id"] == 4
    assert len(result["source_corner_indices"]) == 32
    assert not result["target_identity_decoded"]
