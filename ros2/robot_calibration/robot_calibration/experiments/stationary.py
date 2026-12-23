"""Assess stationary optical scatter separately from repeatability and accuracy."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from industry_cv import estimate_board_pose, pose_scatter

from .solve import load_samples


def evaluate(captures, solution_path):
    solution = json.loads(Path(solution_path).read_text())
    samples, plan = load_samples(captures)
    if len(samples) < 30:
        raise ValueError("stationary assessment requires at least 30 separate images")
    if solution["frames"] != plan["frames"]:
        raise ValueError("camera solution coordinate frames changed")
    for sample in samples:
        for state in (sample["before"], sample["after"]):
            if state["mode"] != "idle" or state["control_lease"]["active"]:
                raise ValueError("nonstationary controller state in observation set")
        if (
            sample["cameras"]["wrist"]["observation"]["pattern_sha256"]
            != solution["pattern_sha256"]
        ):
            raise ValueError("board configuration changed")
    k = solution["wrist_intrinsics"]["camera_matrix"]
    d = solution["wrist_intrinsics"]["distortion_coefficients"]
    estimates = [estimate_board_pose(s["cameras"]["wrist"]["observation"], k, d) for s in samples]
    poses = [np.linalg.inv(np.asarray(e["board_to_camera"])) for e in estimates]
    return {
        "kind": "stationary_observation",
        "accepted_as_repeatability_test": False,
        "solution_sha256": hashlib.sha256(Path(solution_path).read_bytes()).hexdigest(),
        "sample_ids": [s["id"] for s in samples],
        "wrist_camera_in_board_frame": pose_scatter(poses),
        "controller_tcp_in_base_frame": pose_scatter([s["tcp_to_base"] for s in samples]),
        "pnp_rms_px": [e["reprojection_rms_px"] for e in estimates],
        "scope": "stationary optical variation combines image/PnP noise and possible physical drift; not 30 independent robot repeat visits",
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--captures", nargs="+", required=True)
    parser.add_argument("--solution", required=True)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    result = evaluate(args.captures, args.solution)
    with Path(args.output).open("x") as output:
        json.dump(result, output, indent=2)
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
