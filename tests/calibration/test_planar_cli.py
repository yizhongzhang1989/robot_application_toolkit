import json

import pytest
from robot_calibration.cli import main


def test_calibration_cli(tmp_path, capsys):
    source, output = tmp_path / "points.json", tmp_path / "cal.json"
    source.write_text(
        json.dumps(
            {
                "pixels": [[0, 0], [99, 0], [99, 99], [0, 99]],
                "xy_mm": [[0, 0], [99, 0], [99, 99], [0, 99]],
                "image_size": [100, 100],
                "frame_id": "base",
                "plane_z_mm": 10,
            }
        )
    )
    assert main(["calibrate", str(source), "--output", str(output)]) == 0
    assert output.exists()
    assert json.loads(capsys.readouterr().out)["rmse_mm"] < 1e-5


def test_calibration_validation_reports_failure_with_nonzero_exit(tmp_path):
    from robot_calibration import PlanarCalibration

    cal = PlanarCalibration.fit(
        [[0, 0], [99, 0], [99, 99], [0, 99]],
        [[0, 0], [99, 0], [99, 99], [0, 99]],
        [100, 100],
        "base",
        10,
    )
    plane, points, report = (
        tmp_path / "plane.json",
        tmp_path / "points.json",
        tmp_path / "report.json",
    )
    cal.save(plane)
    data = {
        "pixels": [[40, 40]],
        "xy_mm": [[45, 40]],
        "image_size": [100, 100],
        "frame_id": "base",
        "plane_z_mm": 10,
        "max_error_mm": 0.5,
    }
    points.write_text(json.dumps(data))
    args = [
        "validate-calibration",
        str(points),
        "--calibration",
        str(plane),
        "--output",
        str(report),
    ]
    assert main(args) == 3
    assert json.loads(report.read_text())["max_error_mm"] == pytest.approx(5)
    data["xy_mm"] = [[40, 40]]
    points.write_text(json.dumps(data))
    assert main(args) == 0
    assert json.loads(report.read_text())["passed"]
