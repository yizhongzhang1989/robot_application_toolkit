"""Prepare a local replay plan from measured capture poses; never opens hardware."""

import argparse
import copy
import hashlib
import json
from pathlib import Path

from .acquisition import validate_plan
from .solve import load_samples


def replay_plan(captures, start_state):
    samples, source = load_samples(captures)
    if not samples:
        raise ValueError("no measured observations to replay")
    if start_state["frames"] != source["frames"]:
        raise ValueError("controller frames differ from capture")
    if start_state["mode"] != "idle" or start_state["control_lease"]["active"]:
        raise ValueError("replay start must be idle and unleased")
    plan = copy.deepcopy(source)
    plan["start"] = copy.deepcopy(start_state["tcp_pose"])
    plan["settle_s"] = 3.0
    plan["waypoints"] = [
        {
            "id": s["id"],
            "pose": copy.deepcopy(s["after"]["tcp_pose"]),
            "recorded_joint_positions": s["after"]["positions"],
            "recorded_joint_names": s["after"]["joint_names"],
        }
        for s in samples
    ]
    plan["replay_source"] = [
        {
            "report": str(Path(p).resolve() / "report.json"),
            "sha256": hashlib.sha256((Path(p) / "report.json").read_bytes()).hexdigest(),
        }
        for p in captures
    ]
    plan["replay_note"] = (
        "Measured TCP poses replayed through public movel; recorded joints are provenance. "
        "New observations and calibration acceptance required; unchanged board/tool setup required."
    )
    return validate_plan(plan)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--captures", nargs="+", required=True)
    parser.add_argument(
        "--start-state", required=True, help="fresh saved read-only robot state JSON"
    )
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    plan = replay_plan(args.captures, json.loads(Path(args.start_state).read_text()))
    with Path(args.output).open("x") as output:
        json.dump(plan, output, indent=2)
    print(json.dumps({"waypoints": len(plan["waypoints"]), "hardware_executed": False}))


if __name__ == "__main__":
    main()
