"""Translate station captures into the public native calibration workflow."""

import argparse
import hashlib
import json
import shutil
from pathlib import Path


def load_samples(directories):
    samples = []
    seen = set()
    plan = None
    for directory in directories:
        directory = Path(directory).resolve()
        report = json.loads((directory / "report.json").read_text())
        if plan is not None and report["plan"]["frames"] != plan["frames"]:
            raise ValueError("capture coordinate frames changed")
        plan = report["plan"]
        roles = {p["id"]: p.get("split") for p in plan.get("waypoints", [])}
        for entry in report["samples"]:
            if any(role is not None for role in roles.values()):
                entry["split"] = roles.get(entry["id"])
            if entry["id"] in seen:
                raise ValueError("duplicate view identity; choose explicit nonoverlapping runs")
            seen.add(entry["id"])
            for camera in entry["cameras"].values():
                camera["image"] = str(directory / camera["image"])
            samples.append(entry)
    samples.sort(key=lambda x: x["id"])
    return samples, plan


def split_samples(samples):
    roles = [s.get("split") for s in samples]
    if any(role is not None for role in roles):
        if any(role not in ("fit", "validation") for role in roles):
            raise ValueError("every sample needs an explicit fit/validation split")
        fit = [s for s in samples if s["split"] == "fit"]
        held = [s for s in samples if s["split"] == "validation"]
    else:
        # Preserve the recorded split of pre-manifest station captures.
        held = [s for s in samples if int(s["id"][1:]) != 0 and int(s["id"][1:]) % 5 == 0]
        fit = [s for s in samples if s not in held]
    if len(fit) < 30 or len(held) < 6:
        raise ValueError("need >=30 fitting and >=6 separate validation views")
    return fit, held


def solve(directories, output, *, toolkit_root):
    from robot_calibration import CalibrationView, CameraCalibration

    directories = list(map(str, directories))
    samples, plan = load_samples(directories)
    fit, held = split_samples(samples)
    pattern = json.loads(Path(plan["pattern_config"]).read_text())
    for directory in directories:
        other = json.loads((Path(directory) / "report.json").read_text())["plan"]
        if json.loads(Path(other["pattern_config"]).read_text()) != pattern:
            raise ValueError("board configuration changed between captures")
    workflow = CameraCalibration(toolkit_root, pattern)
    fit_ids = {s["id"] for s in fit}
    views = [
        CalibrationView(
            s["id"],
            Path(s["cameras"]["wrist"]["image"]),
            "fit" if s["id"] in fit_ids else "validation",
            s["tcp_to_base"],
        )
        for s in samples
    ]
    root = Path(output).resolve()
    computed = workflow.run(views, root, mode="eye_in_hand", minimum_fit_views=30)
    intrinsic_snapshot = root / computed["reports"]["intrinsics"]["json"]
    native = json.loads(intrinsic_snapshot.read_text())
    result = {
        "schema_version": 2,
        "status": "candidate_only",
        "accepted": False,
        "capture_directories": directories,
        "frames": plan["frames"],
        "pattern_sha256": workflow.pattern_sha256,
        "fit_ids": computed["fit_ids"],
        "held_out_ids": computed["validation_ids"],
        "wrist_intrinsics": {**computed["intrinsics"], "image_size": native["image_size"]},
        "hand_eye": computed["handeye"],
        "validation": computed["validation"],
        "reports": computed["reports"],
        "source_report_sha256": {
            str(Path(d).resolve() / "report.json"): hashlib.sha256(
                (Path(d) / "report.json").read_bytes()
            ).hexdigest()
            for d in directories
        },
        "fixed_camera": {
            "status": "observation_only",
            "metric_3d_validated": False,
            "reason": "a stationary board view cannot identify fixed-camera intrinsics",
        },
        "scope": "optical calibration; TCP and robot execution accuracy require independent evidence",
    }
    for label, destination in [
        ("intrinsics", "upstream-intrinsics.json"),
        ("handeye", "upstream-handeye.json"),
    ]:
        shutil.copyfile(root / computed["reports"][label]["json"], root / destination)
    (root / "result.json").write_text(json.dumps(result, indent=2))
    print(json.dumps({"status": result["status"], "reports": result["reports"]}, indent=2))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--captures", nargs="+", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--toolkit-root", required=True)
    args = parser.parse_args()
    solve(args.captures, args.output, toolkit_root=args.toolkit_root)


if __name__ == "__main__":
    main()
