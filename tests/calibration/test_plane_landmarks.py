from pathlib import Path

import cv2
import numpy as np
import pytest
from robot_calibration import CameraCalibration
from robot_calibration.plane_calibration.landmarks import check_reference, detect_landmarks

TOOLKIT = Path(__file__).resolve().parents[2] / "third_party/camera_calibration_toolkit"
PATTERN = dict(
    pattern_id="grid_board",
    parameters=dict(
        width=3,
        height=2,
        marker_size=0.02,
        marker_spacing=0.005,
    ),
)


def test_native_fixed_ids_survive_occlusion_and_detect_movement():
    model = CameraCalibration(TOOLKIT, PATTERN)
    image = cv2.cvtColor(
        model.pattern.grid_board.generateImage((900, 600), marginSize=40), cv2.COLOR_GRAY2BGR
    )
    reference = detect_landmarks(TOOLKIT, PATTERN, image)
    assert len(reference["anchors"]) == 6
    assert len(detect_landmarks(TOOLKIT, PATTERN, image, "board_corners")["anchors"]) >= 24
    occluded = image.copy()
    occluded[:300, :300] = 255
    observed = detect_landmarks(TOOLKIT, PATTERN, occluded)
    assert 3 <= len(observed["anchors"]) < 6
    assert check_reference(reference, observed)["status"] == "visible_points_checked"
    moved = cv2.warpAffine(
        image, np.float32([[1, 0, 5], [0, 1, 0]]), (900, 600), borderValue=(255, 255, 255)
    )
    with pytest.raises(ValueError, match="已移动"):
        check_reference(reference, detect_landmarks(TOOLKIT, PATTERN, moved))
    empty = detect_landmarks(TOOLKIT, PATTERN, np.full_like(image, 255), "board_corners")
    assert not empty["anchors"]
    assert check_reference(reference, empty)["status"] == "operator_confirmation_required"
