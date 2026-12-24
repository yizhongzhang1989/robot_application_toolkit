"""Read-only acknowledgement of an interrupted, released M1 run."""

import json
import time

from dobot_control import model
from robot_calibration.capture import atomic_json

from robot_calibration_ros.point_capture import identity, require_idle

from ...acquisition import stationary


def acknowledge(marker, args, client, reader, folder, namespace):
    pending = json.loads(marker.read_text())
    if (
        not args.workspace_confirmed
        or args.acknowledge_interruption != pending["plan_sha256"]
        or pending["controller"] != namespace
        or pending["robot_id"] != args.robot
    ):
        raise ValueError("Review the interrupted run, machine and workspace before acknowledging")
    before = client.query_state()
    require_idle(before, released=True)
    stationary(reader)
    after = client.query_state()
    require_idle(after, released=True)
    if (
        identity(before) != identity(after)
        or before["command_generation"] != after["command_generation"]
        or not model.near(before["positions"], after["positions"], model.REST_RANGE)
    ):
        raise RuntimeError("Stationary released controller not confirmed")
    atomic_json(folder / "acknowledged.json", dict(previous=pending, state=after, time=time.time()))
    marker.unlink()
    print("Interruption acknowledged. Generate a new preview; no commands sent.")
