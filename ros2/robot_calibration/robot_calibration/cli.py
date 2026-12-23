"""Fit and check a work plane without ROS or a live controller."""

import argparse
import json
import sys
from pathlib import Path

from .planar import PlanarCalibration


def _write_json(value, output=None):
    data = json.dumps(value, ensure_ascii=False, allow_nan=False)
    if output:
        path = Path(output)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(data + "\n")
    else:
        print(data)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    cal = sub.add_parser("calibrate", help="Fit planar image->robot XY mapping in millimeters")
    cal.add_argument("points", help="JSON with pixels, xy_mm, image_size, frame_id, plane_z_mm")
    cal.add_argument("--output", required=True)
    validation = sub.add_parser("validate-calibration", help="Measure independent point errors")
    validation.add_argument("points", help="JSON with measured holdout point correspondences")
    validation.add_argument("--calibration", required=True)
    validation.add_argument("--output", help="Save report JSON; exit 3 if validation fails")
    args = parser.parse_args(argv)
    try:
        if args.command == "validate-calibration":
            calibration = PlanarCalibration.load(args.calibration)
            report = calibration.validate(**json.loads(Path(args.points).read_text()))
            _write_json(report, args.output)
            return 0 if report["passed"] else 3
        if args.command == "calibrate":
            data = json.loads(Path(args.points).read_text())
            calibration = PlanarCalibration.fit(**data)
            calibration.save(args.output)
            _write_json(
                {
                    "rmse_mm": calibration.rmse_mm,
                    "max_error_mm": calibration.max_error_mm,
                    "note": "Fit residual only; validate independent measured points",
                }
            )
            return 0
    except (ValueError, TypeError, KeyError, OSError) as exc:
        print(json.dumps({"error": str(exc)}, ensure_ascii=False), file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
