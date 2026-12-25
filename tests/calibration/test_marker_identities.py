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
                "height": 3,
                "marker_size": 0.022,
                "marker_spacing": 0.0066,
                "dictionary_id": cv2.aruco.DICT_APRILTAG_36h11,
                "border_bits": 2,
                **parameters,
            },
        },
    )


def test_external_corner_shadow_preserves_identity_but_not_calibration():
    calibration = model(enable_symm_corners=True)
    image = calibration.pattern.generate_pattern_image(pixel_per_square=120, border_pixels=32)
    before = calibration.observe_marker_identities(image)
    assert [marker["id"] for marker in before["markers"]] == list(range(9))
    assert 4 in [marker["id"] for marker in calibration.observe_marker_centers(image)["markers"]]
    corner = np.asarray(before["markers"][4]["corners_px"])[0]
    x, y = np.rint(corner + [5, -5]).astype(int)
    # Shadow a checker junction outside the code, leaving marker bits intact.
    image[y - 2 : y + 3, x - 2 : x + 3] = 0
    strict_before = calibration.observe(image)
    identity = calibration.observe_marker_identities(image)
    assert 4 in [marker["id"] for marker in identity["markers"]]
    assert 4 not in [
        marker["id"] for marker in calibration.observe_marker_centers(image)["markers"]
    ]
    assert calibration.observe(image) == strict_before
    assert identity["corner_source"] == "decoded_marker_boundary"
    assert not identity["calibration_corners_accepted"]
    assert not identity["motion_authorized"] and not identity["lens_distortion_corrected"]
    assert "object_points" not in identity and "corner_indices" not in identity
    assert set(identity["markers"][4]) == {"id", "corners_px"}


def marker_strip(calibration, ids):
    image = np.full((200, 200 * len(ids)), 255, np.uint8)
    for i, marker_id in enumerate(ids):
        image[40:160, i * 200 + 40 : i * 200 + 160] = cv2.aruco.generateImageMarker(
            calibration.pattern.aruco_dict, marker_id, 120, borderBits=2
        )
    return image


def test_real_duplicate_and_foreign_codes_are_excluded():
    calibration = model()
    image = marker_strip(calibration, [4, 4, 2, 20])
    result = calibration.observe_marker_identities(image)
    assert result["found"]
    assert [marker["id"] for marker in result["markers"]] == [2]
    assert result["ambiguous_marker_ids"] == [4]
    assert result["out_of_board_marker_ids"] == [20]
    assert result["image_size"] == [800, 200]


def test_erased_marker_and_blank_image_do_not_reuse_previous_identity():
    calibration = model()
    image = marker_strip(calibration, [4])
    assert calibration.observe_marker_identities(image)["markers"][0]["id"] == 4
    image[65:135, 65:135] = 255
    for missing in (image, np.full_like(image, 255)):
        result = calibration.observe_marker_identities(missing)
        assert not result["found"] and result["markers"] == []


@pytest.mark.parametrize("reverse_x,reverse_y", [(True, False), (False, True), (True, True)])
def test_reversed_layout_keeps_native_ids(reverse_x, reverse_y):
    calibration = model(reverse_x=reverse_x, reverse_y=reverse_y)
    image = calibration.pattern.generate_pattern_image(pixel_per_square=120, border_pixels=32)
    result = calibration.observe_marker_identities(image)
    assert [marker["id"] for marker in result["markers"]] == list(range(9))
    centers = np.asarray([marker["corners_px"] for marker in result["markers"]]).mean(axis=1)
    assert (centers[0, 0] > centers[2, 0]) == reverse_x
    assert (centers[0, 1] > centers[6, 1]) == reverse_y


def test_plain_chessboard_has_no_marker_identity_api():
    calibration = CameraCalibration(
        TOOLKIT,
        {
            "pattern_id": "standard_chessboard",
            "parameters": {"width": 4, "height": 3, "square_size": 0.02},
        },
    )
    with pytest.raises(ValueError, match="detect_marker_corners"):
        calibration.observe_marker_identities(np.zeros((100, 100), np.uint8))
