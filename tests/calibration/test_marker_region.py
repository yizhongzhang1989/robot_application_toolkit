import json
from pathlib import Path

import cv2
import numpy as np
import pytest
from robot_calibration import CameraCalibration

TOOLKIT = Path(__file__).resolve().parents[2] / "third_party/camera_calibration_toolkit"


def fixture(marker_id=4, dictionary_id=cv2.aruco.DICT_APRILTAG_36h11):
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
                "border_bits": 2,
            },
        },
    )
    image = np.full((260, 260), 255, np.uint8)
    image[50:210, 50:210] = cv2.aruco.generateImageMarker(
        calibration.pattern.aruco_dict, marker_id, 160, borderBits=2
    )
    corners = np.array([[50, 50], [209, 50], [209, 209], [50, 209]], float)
    return calibration, image, corners


@pytest.mark.parametrize("rotation", range(4))
def test_region_decodes_observed_code_with_cyclic_proposal(rotation):
    calibration, image, corners = fixture()
    result = calibration.decode_marker_region(image, np.roll(corners, rotation, axis=0))
    assert result["found"] and result["decoded_id"] == 4
    assert result["maximum_bit_corrections"] == 0
    assert result["corner_source"] == "provided_region"
    assert not result["boundary_detected"] and not result["calibration_corners_accepted"]
    assert not result["motion_authorized"]
    assert "center_px" not in result and "object_points" not in result


def test_external_black_bridge_breaks_contour_but_code_is_still_read():
    calibration, image, corners = fixture()
    assert 4 in [m["id"] for m in calibration.observe_marker_identities(image)["markers"]]
    # The 20-pixel overlap stays within the 32-pixel black border; code bits
    # are untouched while its external contour joins the image edge.
    image[:70, :70] = 0
    assert 4 not in [m["id"] for m in calibration.observe_marker_identities(image)["markers"]]
    result = calibration.decode_marker_region(image, corners)
    assert result["found"] and result["decoded_id"] == 4


def test_perspective_bgr_region_reads_the_actual_code():
    calibration, image, corners = fixture()
    proposed = np.array([[50, 20], [230, 65], [180, 240], [10, 190]], np.float32)
    transform = cv2.getPerspectiveTransform(corners.astype(np.float32), proposed)
    image = cv2.warpPerspective(image, transform, (260, 260), borderValue=255)
    result = calibration.decode_marker_region(cv2.cvtColor(image, cv2.COLOR_GRAY2BGR), proposed)
    assert result["found"] and result["decoded_id"] == 4


def test_different_region_code_is_not_assigned_the_expected_board_id():
    calibration, image, corners = fixture(marker_id=7)
    result = calibration.decode_marker_region(image, corners)
    assert result["found"] and result["decoded_id"] == 7
    calibration, image, corners = fixture(marker_id=20)
    result = calibration.decode_marker_region(image, corners)
    assert not result["found"] and result["decoded_id"] == 20
    assert result["rejection_reason"] == "code_outside_board"


@pytest.mark.parametrize("dictionary_id", [cv2.aruco.DICT_APRILTAG_36h11, cv2.aruco.DICT_6X6_250])
def test_one_flipped_code_bit_is_rejected_without_dictionary_correction(dictionary_id):
    calibration, image, corners = fixture(dictionary_id=dictionary_id)
    image[82:98, 82:98] = 255 - image[82:98, 82:98]
    result = calibration.decode_marker_region(image, corners)
    assert not result["found"] and result["rejection_reason"] == "no_exact_dictionary_code"


def test_nonblack_border_is_not_repaired_by_the_proposal():
    calibration, image, corners = fixture()
    image[50:66, 50:66] = 255
    result = calibration.decode_marker_region(image, corners)
    assert not result["found"] and result["rejection_reason"] == "nonblack_border"


@pytest.mark.parametrize("kind", ["blank", "low_contrast", "covered_code", "mixed_cell"])
def test_unreadable_or_uncertain_pixels_are_rejected(kind):
    calibration, image, corners = fixture()
    if kind == "blank":
        image[:] = 255
    elif kind == "low_contrast":
        image = (image.astype(float) / 255 * 20 + 100).astype(np.uint8)
    elif kind == "covered_code":
        image[82:178, 82:178] = 0
    else:
        image[82:90, 82:98] = 255 - image[82:90, 82:98]
    assert not calibration.decode_marker_region(image, corners)["found"]


@pytest.mark.parametrize(
    "corners",
    [
        [[-1, 50], [209, 50], [209, 209], [50, 209]],
        [[50, 50], [209, 209], [209, 50], [50, 209]],
        [[50, 209], [209, 209], [209, 50], [50, 50]],
        [[50, 50], [209, 50], [209, float("nan")], [50, 209]],
    ],
)
def test_invalid_or_reflected_proposals_are_rejected(corners):
    calibration, image, _ = fixture()
    with pytest.raises(ValueError, match="region"):
        calibration.decode_marker_region(image, corners)


def test_insufficient_source_resolution_cannot_be_fixed_by_upsampling():
    calibration, image, corners = fixture()
    image = cv2.resize(image, (26, 26))
    result = calibration.decode_marker_region(image, corners / 10)
    assert not result["found"]
    assert result["rejection_reason"] == "insufficient_source_resolution"
    assert "cell_evidence" not in result


@pytest.mark.parametrize("rotation", range(4))
def test_uncertain_cell_evidence_follows_the_proposal_without_repair(rotation):
    calibration, image, corners = fixture()
    image[82:90, 82:98] = 255 - image[82:90, 82:98]
    result = calibration.decode_marker_region(image, np.roll(corners, rotation, axis=0))
    assert not result["found"] and result["decoded_id"] is None
    assert result["rejection_reason"] == "uncertain_cells"
    evidence = json.loads(json.dumps(result))["cell_evidence"]
    expected = [(2, 2), (2, 7), (7, 7), (7, 2)][rotation]
    assert evidence["uncertain_cells"] == [list(expected)]
    assert evidence["pixel_agreement"][expected[0]][expected[1]] < 0.9
    assert evidence["coordinate_frame"] == "rectified_proposed_region"
    assert evidence["grid_size"] == 10 and evidence["border_bits"] == 2
    assert evidence["samples_per_cell"] == 36
    assert np.asarray(evidence["mean_intensity"]).shape == (10, 10)
    assert not result["motion_authorized"] and result["maximum_bit_corrections"] == 0


def test_border_and_contrast_evidence_preserve_distinct_rejections():
    calibration, image, corners = fixture()
    image[50:66, 50:66] = 255
    result = calibration.decode_marker_region(image, corners)
    assert not result["found"] and result["rejection_reason"] == "nonblack_border"
    assert result["cell_evidence"]["nonblack_border_cells"] == [[0, 0]]
    assert result["cell_evidence"]["uncertain_cells"] == []
    assert result["cell_evidence"]["contrast_passed"]
    image = (image.astype(float) / 255 * 20 + 100).astype(np.uint8)
    result = calibration.decode_marker_region(image, corners)
    assert not result["found"] and result["rejection_reason"] == "uncertain_cells"
    assert not result["cell_evidence"]["contrast_passed"]


@pytest.mark.parametrize("rotation", range(4))
def test_partial_code_compatibility_keeps_strict_failure_and_actual_rotation(rotation):
    calibration, image, corners = fixture()
    image[82:90, 82:98] = 255 - image[82:90, 82:98]
    corners = np.roll(corners, rotation, axis=0)
    strict = calibration.decode_marker_region(image, corners)
    result = calibration.inspect_marker_region_codes(image, corners)
    assert result["strict_decode"] == strict and not strict["found"]
    assert result["known_data_cells"] == 35 and result["total_data_cells"] == 36
    assert result["zero_mismatch_candidate_count"] == 1
    candidate = result["unique_compatible_candidate"]
    assert candidate["id"] == 4 and candidate["in_configured_board"]
    assert candidate["rotation_ccw_quarter_turns"] == (-rotation) % 4
    assert result["candidate_margin_bits"] >= 1
    assert result["known_cell_contrast_passed"]
    assert not result["partial_identity_accepted"]
    assert not result["motion_authorized"] and not result["code_bits_repaired"]
    json.dumps(result)


def test_partial_analysis_does_not_correct_a_confident_wrong_bit():
    calibration, image, corners = fixture()
    image[82:98, 82:98] = 255 - image[82:98, 82:98]
    result = calibration.inspect_marker_region_codes(image, corners)
    assert result["known_data_cells"] == 36
    assert result["minimum_mismatch_count"] == 1
    assert result["zero_mismatch_candidate_count"] == 0
    assert result["unique_compatible_candidate"] is None
    assert not result["code_bits_repaired"] and not result["strict_decode"]["found"]


def test_partial_analysis_does_not_filter_dictionary_to_expected_board_ids():
    calibration, image, corners = fixture(marker_id=20)
    result = calibration.inspect_marker_region_codes(image, corners)
    assert result["unique_compatible_candidate"]["id"] == 20
    assert not result["unique_compatible_candidate"]["in_configured_board"]
    assert result["strict_decode"]["rejection_reason"] == "code_outside_board"
    assert not result["partial_identity_accepted"]


def test_ambiguous_unknown_cells_do_not_produce_an_identity():
    calibration, image, corners = fixture()
    for row in range(2, 8):
        for col in range(2, 8):
            y, x = 50 + row * 16, 50 + col * 16
            image[y : y + 8, x : x + 16] = 255 - image[y : y + 8, x : x + 16]
    result = calibration.inspect_marker_region_codes(image, corners)
    assert result["known_data_cells"] == 0 and len(result["unknown_data_cells"]) == 36
    assert result["zero_mismatch_candidate_count"] == result["dictionary_candidate_count"]
    assert result["unique_compatible_candidate"] is None
    assert result["candidate_margin_bits"] == 0 and result["known_cell_contrast"] is None
    assert not result["known_cell_contrast_passed"] and not result["partial_identity_accepted"]


def test_candidate_compatibility_does_not_hide_low_contrast_or_border_failure():
    calibration, image, corners = fixture()
    image[50:66, 50:66] = 255
    image = (image.astype(float) / 255 * 20 + 100).astype(np.uint8)
    result = calibration.inspect_marker_region_codes(image, corners)
    assert result["unique_compatible_candidate"]["id"] == 4
    assert not result["known_cell_contrast_passed"]
    assert result["strict_decode"]["cell_evidence"]["nonblack_border_cells"] == [[0, 0]]
    assert not result["strict_decode"]["found"] and not result["partial_identity_accepted"]


def test_no_partial_analysis_without_original_sampling_resolution():
    calibration, image, corners = fixture()
    result = calibration.inspect_marker_region_codes(cv2.resize(image, (26, 26)), corners / 10)
    assert not result["analysis_available"]
    assert result["unavailable_reason"] == "insufficient_source_resolution"
    assert result["unique_compatible_candidate"] is None
