"""Generate unchanged native reports through the public vision library."""

import argparse
import hashlib
import json
import shutil
from pathlib import Path

import numpy as np


def export_reports(solution, output, toolkit_root):
    from robot_calibration import restore_calibration_report

    solution, output = Path(solution).resolve(), Path(output).resolve()
    result = json.loads((solution / "result.json").read_text())
    if set(result["fit_ids"]) & set(result["held_out_ids"]):
        raise ValueError("validation views overlap fitting views")
    intrinsic = json.loads((solution / "upstream-intrinsics.json").read_text())
    handeye = json.loads((solution / "upstream-handeye.json").read_text())
    if intrinsic["image_paths"] != handeye["image_paths"]:
        raise ValueError("intrinsic and hand-eye images differ")
    if len(intrinsic["image_paths"]) != len(result["fit_ids"]):
        raise ValueError("saved fitting image count differs from station result")
    if [Path(p).name.rsplit("-a", 1)[0] for p in intrinsic["image_paths"]] != result["fit_ids"]:
        raise ValueError("saved image order differs from station fit identities")
    for left, right in [
        (result["wrist_intrinsics"]["camera_matrix"], intrinsic["camera_matrix"]),
        (result["hand_eye"]["cam2end_matrix"], handeye["cam2end_matrix"]),
    ]:
        if not np.allclose(left, right, rtol=1e-6, atol=1e-7):
            raise ValueError("native calibration differs from station result")
    output.mkdir(parents=True, exist_ok=False)
    source = output / "source"
    source.mkdir()
    manifest = {"mode": "restore_saved_state_without_refitting", "reports": {}, "source_sha256": {}}
    for name in ("result.json", "upstream-intrinsics.json", "upstream-handeye.json"):
        shutil.copyfile(solution / name, source / name)
        manifest["source_sha256"][name] = hashlib.sha256((source / name).read_bytes()).hexdigest()
    for label, name, mode in [
        ("intrinsics", "upstream-intrinsics.json", "intrinsic"),
        ("handeye", "upstream-handeye.json", "eye_in_hand"),
    ]:
        generated = restore_calibration_report(
            toolkit_root, solution / name, output / label, mode=mode
        )
        generated["html"] = str(Path(label) / generated["html"])
        generated["json"] = str(Path(label) / generated["json"])
        manifest["reports"][label] = generated
    for name, digest in manifest["source_sha256"].items():
        if hashlib.sha256((solution / name).read_bytes()).hexdigest() != digest:
            raise RuntimeError("source changed while exporting reports")
    (output / "manifest.json").write_text(json.dumps(manifest, indent=2))
    print(json.dumps(manifest["reports"], indent=2))
    return manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--solution", required=True)
    parser.add_argument(
        "--output", required=True, help="New directory; existing results are preserved"
    )
    parser.add_argument("--toolkit-root", required=True)
    parser.add_argument(
        "--recompute",
        action="store_true",
        help="Re-fit original captures and generate native reports",
    )
    args = parser.parse_args()
    if args.recompute:
        from .solve import solve

        source = json.loads((Path(args.solution) / "result.json").read_text())
        solve(source["capture_directories"], args.output, toolkit_root=args.toolkit_root)
    else:
        export_reports(args.solution, args.output, args.toolkit_root)


if __name__ == "__main__":
    main()
