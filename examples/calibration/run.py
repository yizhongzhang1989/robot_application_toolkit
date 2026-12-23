"""Run the toolkit's native workflow from a caller-owned image/pose manifest."""

import argparse
import json
from pathlib import Path

from robot_calibration import CalibrationView, CameraCalibration


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--toolkit-root", required=True)
    parser.add_argument("--manifest", required=True)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    source = Path(args.manifest).resolve()
    manifest = json.loads(source.read_text())
    views = [
        CalibrationView(
            row["id"], source.parent / row["image"], row["split"], row.get("end_to_base")
        )
        for row in manifest["views"]
    ]
    workflow = CameraCalibration(args.toolkit_root, manifest["pattern"])
    result = workflow.run(
        views,
        args.output,
        mode=manifest["mode"],
        minimum_fit_views=manifest.get("minimum_fit_views", 10),
    )
    print(json.dumps({"status": result["status"], "reports": result["reports"]}, indent=2))


if __name__ == "__main__":
    main()
