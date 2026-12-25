"""Shared read-only pattern resources; geometry and forms belong to the toolkit."""

import base64
import json
import mimetypes
from importlib.resources import files


def pattern_resource(toolkit, path):
    if path in {
        "/calibration-assets/web/pattern-picker.js",
        "/calibration-assets/web/pattern-picker.css",
        "/calibration-assets/web/pattern-picker.html",
    }:
        name = path.rsplit("/", 1)[1]
        return (
            200,
            files("robot_calibration_ros").joinpath("profiles/calibration/" + name).read_bytes(),
            mimetypes.guess_type(name)[0],
        )
    scripts = {
        "/calibration-assets/toolkit/chessboard-config.js",
        "/calibration-assets/toolkit/pattern-modal.js",
    }
    if path not in scripts | {"/api/calibration/patterns", "/api/verify/patterns"}:
        return None
    if toolkit is None:
        raise ValueError("未配置 camera_calibration_toolkit 路径，无法加载标定板选择器")
    if path in scripts:
        return (
            200,
            (toolkit / "web/static/js" / path.rsplit("/", 1)[1]).read_bytes(),
            "text/javascript",
        )
    from robot_calibration import CameraCalibration

    return (
        200,
        json.dumps(CameraCalibration.pattern_configurations(toolkit), allow_nan=False).encode(),
        "application/json",
    )


def pattern_preview(toolkit, payload):
    from robot_calibration import CameraCalibration

    if toolkit is None:
        raise ValueError("未配置 camera_calibration_toolkit 路径")
    pattern, png = CameraCalibration.preview_pattern(toolkit, payload["pattern"])
    return dict(pattern=pattern, png=base64.b64encode(png).decode("ascii"))
