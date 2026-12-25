from pathlib import Path

import cv2
import numpy as np
import pytest
from robot_calibration import CameraCalibration

TOOLKIT = Path(__file__).resolve().parents[2] / "third_party/camera_calibration_toolkit"


def model(**parameters):
    return CameraCalibration(
        TOOLKIT,
        {
            "pattern_id": "grid_board",
            "parameters": {
                "width": 3,
                "height": 2,
                "marker_size": 0.02,
                "marker_spacing": 0.005,
                **parameters,
            },
        },
    )


def test_perspective_center_and_reversed_native_identity(monkeypatch):
    calibration = model(reverse_x=True)
    objects = calibration.pattern.generate_object_points().reshape(-1, 3)
    # Perspective center (50, 190/3) differs from the vertex mean (50, 50).
    quad = np.array([[10, 10], [90, 10], [70, 90], [30, 90]], float)
    # Detected markers arrive out of order. Native identity must survive.
    indices = [4, 5, 6, 7, 0, 1, 2, 3]
    pixels = np.concatenate([quad, quad + [100, 0]])
    monkeypatch.setattr(calibration, "detect", lambda _: (objects[indices], pixels))
    result = calibration.observe_marker_centers(np.zeros((120, 220, 3), np.uint8))
    assert [m["id"] for m in result["markers"]] == [0, 1]
    np.testing.assert_allclose(result["markers"][1]["center_px"], [50, 190 / 3])
    np.testing.assert_allclose(result["markers"][1]["board_center_m"], objects[4:8].mean(axis=0))
    assert not result["motion_authorized"] and not result["lens_distortion_corrected"]


@pytest.mark.parametrize(
    "pixels",
    [
        [[10, 10], [90, 90], [90, 10], [10, 90]],  # self-intersection
        [[10, 10], [20, 10], [30, 10], [40, 10]],  # collinear
        [[-10, 10], [90, 10], [90, 90], [-10, 90]],  # cropped
    ],
)
def test_invalid_quadrilateral_does_not_become_a_target(monkeypatch, pixels):
    calibration = model()
    objects = calibration.pattern.generate_object_points().reshape(-1, 3)
    monkeypatch.setattr(calibration, "detect", lambda _: (objects[:4], np.array(pixels)))
    assert calibration.observe_marker_centers(np.zeros((100, 100, 3), np.uint8))["markers"] == []


def test_partial_marker_and_missing_board(monkeypatch):
    calibration = model()
    objects = calibration.pattern.generate_object_points().reshape(-1, 3)
    monkeypatch.setattr(
        calibration, "detect", lambda _: (objects[:3], np.array([[10, 10], [90, 10], [90, 90]]))
    )
    assert calibration.observe_marker_centers(np.zeros((100, 100, 3), np.uint8))["markers"] == []
    monkeypatch.setattr(calibration, "detect", lambda _: None)
    assert calibration.observe_marker_centers(np.zeros((100, 100, 3), np.uint8))["markers"] == []


def test_real_detector_recovers_rendered_markers():
    calibration = model()
    image = calibration.pattern.grid_board.generateImage((900, 600), marginSize=40)
    observation = calibration.observe_marker_centers(cv2.cvtColor(image, cv2.COLOR_GRAY2BGR))
    assert [m["id"] for m in observation["markers"]] == list(range(6))
    assert observation["count"] == 24


def test_plain_chessboard_is_not_a_marker_grid():
    calibration = CameraCalibration(
        TOOLKIT,
        {
            "pattern_id": "standard_chessboard",
            "parameters": {"width": 4, "height": 3, "square_size": 0.02},
        },
    )
    with pytest.raises(ValueError, match="detect_marker_corners"):
        calibration.observe_marker_centers(np.zeros((100, 100, 3), np.uint8))
