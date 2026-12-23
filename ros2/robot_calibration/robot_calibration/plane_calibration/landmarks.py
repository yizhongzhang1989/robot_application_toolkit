"""Fixed image landmarks; robot correspondence still requires measured alignment."""

import numpy as np

from robot_calibration.camera import CameraCalibration


def detect_landmarks(toolkit_root, pattern, image, kind="marker_centers"):
    calibration = CameraCalibration(toolkit_root, pattern)
    if kind == "marker_centers":
        observation = calibration.observe_marker_centers(image)
        anchors = [
            dict(id=f"marker_{p['id']}", pixel=p["center_px"], board_point_m=p["board_center_m"])
            for p in observation["markers"]
        ]
    elif kind == "board_corners":
        observation = calibration.observe(image)
        anchors = [
            dict(id=f"corner_{i}", pixel=p, board_point_m=q)
            for i, p, q in zip(
                observation.get("corner_indices", []),
                observation.get("image_points", []),
                observation.get("object_points_m", []),
                strict=True,
            )
        ]
    else:
        raise ValueError("固定点检测仅支持 marker_centers 或 board_corners")
    return dict(
        kind=kind,
        anchors=anchors,
        pattern=calibration.pattern_config,
        pattern_sha256=calibration.pattern_sha256,
    )


def check_reference(reference, observed, *, tolerance_px=2.0):
    """Compare identified visible landmarks, never infer an occluded contact point."""
    known = {a["id"]: a["pixel"] for a in reference["anchors"]}
    common = [a for a in observed["anchors"] if a["id"] in known]
    errors = [float(np.linalg.norm(np.array(a["pixel"]) - known[a["id"]])) for a in common]
    if errors and max(errors) > tolerance_px:
        raise ValueError("标定板或相机已移动，请重新建立固定点会话")
    spread = (
        len(common) >= 3
        and np.linalg.matrix_rank(
            np.array([a["pixel"] for a in common]) - np.mean([a["pixel"] for a in common], axis=0)
        )
        == 2
    )
    return dict(
        status="visible_points_checked" if spread else "operator_confirmation_required",
        common_ids=[a["id"] for a in common],
        max_displacement_px=max(errors, default=None),
        tolerance_px=tolerance_px,
        scope="visible landmark stability only; TCP alignment and contact are not measured",
    )
