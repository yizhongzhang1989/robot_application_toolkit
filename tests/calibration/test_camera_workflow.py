import json
from pathlib import Path

import numpy as np
import pytest
from robot_calibration import (
    CalibrationView,
    CameraCalibration,
    evaluate_corner_visits,
    restore_calibration_report,
)
from robot_calibration.camera import rigid_transform

TOOLKIT = Path(__file__).resolve().parents[2] / "third_party/camera_calibration_toolkit"


def workflow(kind="standard_chessboard", **kwargs):
    parameters = {"width": 3, "height": 2, "square_size": 0.02}
    if kind == "grid_board":
        parameters = {"width": 3, "height": 2, "marker_size": 0.02, "marker_spacing": 0.005}
    if kind == "charuco_board":
        parameters = {"width": 4, "height": 3, "square_size": 0.02, "marker_size": 0.01}
    parameters.update(kwargs)
    return CameraCalibration(TOOLKIT, {"pattern_id": kind, "parameters": parameters})


@pytest.mark.parametrize(
    "kind,count",
    [
        ("standard_chessboard", 6),
        ("charuco_board", 6),
        ("grid_board", 24),
    ],
)
def test_full_point_order_and_transform(kind, count):
    model = workflow(kind)
    transform = np.array([[0, -1, 0, 0.1], [1, 0, 0, 0.2], [0, 0, 1, 0.3], [0, 0, 0, 1]])
    sequence = model.ordered_corners(transform, frame="measured_base")
    assert len(sequence["corners"]) == count
    native = model.pattern.generate_object_points().reshape(-1, 3)
    for i, row in enumerate(sequence["corners"]):
        assert row["index"] == i
        np.testing.assert_array_equal(row["board_point_m"], native[i])
        np.testing.assert_allclose(row["point_m"], transform[:3, :3] @ native[i] + transform[:3, 3])
    assert not sequence["motion_authorized"]


def test_grid_reverse_is_delegated_to_toolkit():
    normal = workflow("grid_board").ordered_corners()
    reverse = workflow("grid_board", reverse_x=True).ordered_corners()
    assert len(reverse["corners"]) == 24
    assert normal["corners"][0]["point_m"] != reverse["corners"][0]["point_m"]


@pytest.mark.parametrize("kind", ["standard_chessboard", "charuco_board", "grid_board"])
def test_observation_preserves_native_identity_for_a_partial_reordered_view(monkeypatch, kind):
    model = workflow(kind)
    points = model.pattern.generate_object_points().reshape(-1, 3)
    indices = [5, 0, 3]
    monkeypatch.setattr(
        model, "detect", lambda _: (points[indices], np.array([[10, 20], [30, 40], [50, 60]]))
    )
    observation = model.observe(np.zeros((100, 200, 3), np.uint8))
    assert observation["corner_indices"] == indices
    assert observation["count"] == 3 and observation["image_size"] == [200, 100]


@pytest.mark.parametrize("matrix", [np.zeros((4, 4)), np.diag([-1, 1, 1, 1]), np.eye(3)])
def test_rejects_non_rigid_transform(matrix):
    with pytest.raises(ValueError):
        rigid_transform(matrix)


def test_requires_destination_frame():
    with pytest.raises(ValueError, match="destination"):
        workflow().ordered_corners(np.eye(4))


def test_failed_missing_and_out_of_order_visits_remain_incomplete():
    sequence = workflow().ordered_corners()
    observations = [
        {
            "index": c["index"],
            "status": "measured",
            "point_m": np.array(c["point_m"]) + [0.001, 0, 0],
        }
        for c in sequence["corners"]
    ]
    result = evaluate_corner_visits(
        sequence, observations, frame="board", measurement_source="external camera"
    )
    assert result["complete"] and result["max_m"] == pytest.approx(0.001)
    assert not result["accepted"]
    result = evaluate_corner_visits(
        sequence, observations[::-1], frame="board", measurement_source="external camera"
    )
    assert not result["complete"] and not result["in_order"]
    observations[2] = {"index": 2, "status": "contact_failed"}
    result = evaluate_corner_visits(
        sequence, observations[:-1], frame="board", measurement_source="external camera"
    )
    assert not result["complete"]
    assert result["visits"][2]["status"] == "contact_failed"
    assert result["visits"][5]["status"] == "missing"


def test_image_duplication_is_not_independent_validation():
    directory = TOOLKIT / "sample_data/eye_in_hand_test_data"
    image = directory / "0.jpg"
    views = [CalibrationView(str(i), image, "fit" if i < 10 else "validation") for i in range(11)]
    with pytest.raises(ValueError, match="duplicate images"):
        workflow().run(views, "unused-output")


def test_toolkit_is_explicit_and_does_not_replace_core_import():
    import sys

    before = sys.modules.get("core")
    workflow()
    assert sys.modules.get("core") is before
    with pytest.raises(ValueError, match="initialize"):
        CameraCalibration(TOOLKIT / "missing", {})


def test_native_sample_fit_and_validation_reports(tmp_path):
    directory = TOOLKIT / "sample_data/eye_in_hand_test_data"
    pattern = json.loads((directory / "chessboard_config.json").read_text())
    images = sorted(directory.glob("*.jpg"))
    views = [
        CalibrationView(
            path.stem,
            path,
            "validation" if i % 5 == 4 else "fit",
            json.loads(path.with_suffix(".json").read_text())["end2base"],
        )
        for i, path in enumerate(images)
    ]
    result = CameraCalibration(TOOLKIT, pattern).run(
        views, tmp_path / "result", mode="eye_in_hand", minimum_fit_views=5
    )
    assert result["status"] == "computed"
    assert result["intrinsics"]["rms_error"] < 0.5
    assert not set(result["fit_ids"]) & set(result["validation_ids"])
    assert all(v["status"] == "measured" for v in result["validation"])
    assert all(v["chain_reprojection_rms_px"] < 5 for v in result["validation"])
    for label, page in result["reports"].items():
        assert (tmp_path / "result" / page["html"]).is_file()
        assert list((tmp_path / "result" / label / "reprojection").glob("*.jpg"))
        snapshot = tmp_path / "result" / page["json"]
        before = snapshot.read_bytes()
        mode = "intrinsic" if label == "intrinsics" else "eye_in_hand"
        restored = restore_calibration_report(
            TOOLKIT, snapshot, tmp_path / ("restored-" + label), mode=mode
        )
        assert snapshot.read_bytes() == before
        assert (tmp_path / ("restored-" + label) / restored["html"]).is_file()
        original = json.loads(before)
        after = json.loads((tmp_path / ("restored-" + label) / restored["json"]).read_text())
        np.testing.assert_allclose(after["camera_matrix"], original["camera_matrix"], rtol=1e-6)
        assert len(after["image_points"]) == len(original["image_points"])
        with pytest.raises(FileExistsError):
            restore_calibration_report(
                TOOLKIT, snapshot, tmp_path / ("restored-" + label), mode=mode
            )
    inputs = json.loads((tmp_path / "result/input.json").read_text())
    assert inputs["views"][-1]["id"] == views[-1].identity
    assert inputs["views"][-1]["end_to_base"] == views[-1].end_to_base
