"""Assess independent optical return visits; confirmation frames are not repetitions."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from industry_cv import estimate_board_pose, pose_scatter

from .acquisition import pose_distance


def open_loop_visits(report):
    samples = {sample["id"]: sample for sample in report["samples"]}
    moves = {move["id"] for move in report.get("moves", [])}
    previous_pose = report["plan"].get("start")
    previous_measured = report.get("initial", {}).get("tcp_pose")
    result = []
    for entry in report["plan"]["waypoints"]:
        if "reference_id" not in entry:
            previous_pose = entry.get("pose")
            previous_measured = samples.get(entry["id"], {}).get("after", {}).get("tcp_pose")
            continue
        if entry["id"] not in moves:
            continue
        if entry.get("pose") == previous_pose:
            raise ValueError("a repeated stationary image is not a return visit")
        previous_pose = entry.get("pose")
        sample = samples.get(entry["id"])
        measured = (sample or {}).get("after", {}).get("tcp_pose")
        departure = (
            pose_distance(previous_measured, measured)
            if previous_measured is not None and measured is not None
            else None
        )
        independent_return = departure is not None and (
            departure[0] >= 0.002 or departure[1] >= 0.01
        )
        previous_measured = measured
        result.append(
            {
                "target_id": entry["id"],
                "reference_id": entry["reference_id"],
                "requested_pose": entry["pose"],
                "converged": None,
                "sample": sample,
                "independent_return_verified": independent_return,
                "measured_departure_m_rad": departure,
                "iterations": 0,
                "failure": report.get("error") if sample is None else None,
                "scope": "open-loop return observation; no visual convergence claim",
            }
        )
    return result


def visits(report):
    if "visual_targets" not in report["plan"]:
        return open_loop_visits(report)
    groups = {}
    for row in report.get("visual_refinement", []):
        groups.setdefault(row["id"], []).append(row)
    target_ids = {w["id"] for w in report["plan"]["waypoints"]}
    for move in report.get("moves", []):
        if move["id"] in target_ids:
            groups.setdefault(move["id"], [])
    samples = {s["id"]: s for s in report["samples"]}
    result = []
    previous_measured = report.get("initial", {}).get("tcp_pose")
    for target_id, rows in groups.items():
        if not rows:
            result.append(
                {
                    "target_id": target_id,
                    "reference_id": report["plan"]["visual_targets"][target_id]["source_id"],
                    "converged": False,
                    "sample": None,
                    "initial_error_m": None,
                    "final_error_m": None,
                    "iterations": 0,
                    "failure": report.get("error", "movement started without a usable observation"),
                }
            )
            previous_measured = None
            continue
        final = rows[-1]
        confirmed = bool(final["converged"])
        if confirmed:
            if len(rows) < 2 or any(
                r["camera_position_error_m"] >= 0.00015 or r["camera_angle_error_rad"] >= 0.0015
                for r in rows[-2:]
            ):
                raise ValueError("convergence lacks two passing confirmation frames")
            frames = [samples[r["sample_id"]]["cameras"]["wrist"] for r in rows[-2:]]
            if (
                frames[1]["sequence"] <= frames[0]["sequence"]
                or frames[1]["received_monotonic"] <= frames[0]["received_monotonic"]
            ):
                raise ValueError("confirmation reused the same camera frame")
        sample = samples[final["sample_id"]]
        measured = sample.get("after", {}).get("tcp_pose")
        departure = (
            pose_distance(previous_measured, measured)
            if previous_measured is not None and measured is not None
            else None
        )
        independent_return = departure is not None and (
            departure[0] >= 0.002 or departure[1] >= 0.01
        )
        previous_measured = measured
        result.append(
            {
                "target_id": target_id,
                "reference_id": report["plan"]["visual_targets"][target_id]["source_id"],
                "converged": confirmed,
                "sample": sample,
                "independent_return_verified": independent_return,
                "measured_departure_m_rad": departure,
                "initial_error_m": rows[0]["camera_position_error_m"],
                "final_error_m": final["camera_position_error_m"],
                "iterations": len(rows),
            }
        )
    return result


def evaluate(captures, solution_path):
    solution = json.loads(Path(solution_path).read_text())
    k, d = (
        solution["wrist_intrinsics"][key] for key in ("camera_matrix", "distortion_coefficients")
    )
    groups = {}
    requested, attempted = 0, 0
    for directory in captures:
        report = json.loads((Path(directory) / "report.json").read_text())
        if report["plan"]["frames"] != solution["frames"]:
            raise ValueError("capture frames differ from solution")
        # Do not pool different feedback policies or controller settings.
        condition = {
            "controller_values": report["settings"]["values"],
            "sampling_mode": report["plan"].get("sampling_mode", "record_only"),
            "settle_s": report["plan"].get("settle_s", 0.5),
            "speed_m_s": report["plan"]["speed_m_s"],
            "angular_speed_rad_s": report["plan"]["angular_speed_rad_s"],
            "visual_update_mode": report["plan"].get("visual_update_mode", "unspecified"),
            "policy_note": report["plan"].get("visual_update"),
            "visual_gain": report["plan"].get("visual_gain", 0.7),
            "visual_iterations": report["plan"].get("visual_iterations", 7),
            "configured_experiments": {
                key: value for key, value in report["plan"].items() if key.endswith("_experiment")
            },
            "sampling_stable_s": report["plan"].get("sampling_stable_s", 0.7),
        }
        condition_hash = hashlib.sha256(json.dumps(condition, sort_keys=True).encode()).hexdigest()
        requested += sum(
            "visual_targets" in report["plan"] or "reference_id" in entry
            for entry in report["plan"]["waypoints"]
        )
        for visit in visits(report):
            attempted += 1
            key = condition_hash + ":" + visit["reference_id"]
            group = groups.setdefault(
                key, {"condition": condition, "reference_id": visit["reference_id"], "visits": []}
            )
            if visit.get("requested_pose") is not None:
                if (
                    group.setdefault("requested_pose", visit["requested_pose"])
                    != visit["requested_pose"]
                ):
                    raise ValueError(
                        "one repeat target identity refers to different requested poses"
                    )
            sample = visit.pop("sample")
            if sample is None:
                group["visits"].append({**visit, "capture_directory": str(directory)})
                continue
            observation = sample["cameras"]["wrist"]["observation"]
            if observation["pattern_sha256"] != solution["pattern_sha256"]:
                raise ValueError("board configuration changed")
            pose = estimate_board_pose(observation, k, d)
            group["visits"].append(
                {
                    **visit,
                    "capture_directory": str(directory),
                    "sample_id": sample["id"],
                    "camera_to_board": np.linalg.inv(pose["board_to_camera"]).tolist(),
                    "pnp_rms_px": pose["reprojection_rms_px"],
                }
            )
    for group in groups.values():
        good = [v for v in group["visits"] if v["converged"]]
        observed = [v for v in group["visits"] if "camera_to_board" in v]
        independent = [v for v in observed if v.get("independent_return_verified", True)]
        group["attempted"] = len(group["visits"])
        group["observed"] = len(observed)
        group["converged"] = len(good)
        group["independent_observed_returns"] = len(independent)
        group["sufficient_repetitions"] = len(independent) >= 30
        group["scatter"] = (
            pose_scatter([v["camera_to_board"] for v in observed]) if len(observed) >= 2 else None
        )
        group["converged_subset_scatter"] = (
            pose_scatter([v["camera_to_board"] for v in good]) if len(good) >= 2 else None
        )
        group["all_attempts_observed"] = len(observed) == len(group["visits"])
        group["all_attempts_converged"] = len(good) == len(group["visits"])
    return {
        "kind": "independent_optical_return_visits",
        "requested_visits": requested,
        "attempted_visits": attempted,
        "unobserved_requested_visits": requested - attempted,
        "groups": list(groups.values()),
        "tcp_absolute_accuracy_verified": False,
        "scope": "one final camera pose per return visit, using a stationary board; suction TCP/contact and absolute base accuracy not established",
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
    print(json.dumps({k: v for k, v in result.items() if k != "groups"}, indent=2))


if __name__ == "__main__":
    main()
