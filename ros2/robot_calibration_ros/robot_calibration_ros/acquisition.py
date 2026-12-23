"""One stationary acquisition window shared by calibration and reconstruction."""

import time

from robot_application_toolkit.console_control import fresh_state
from robot_calibration.geometry import pose_distance
from robot_calibration.sessions import (
    RobotNotStationary,
    capture_authority,
    validate_capture_state,
)


def stationary_frames(
    reader, *, client, mode, cancel, check_camera, owner=None, observe=None, feedback_reader=None
):
    def read_robot():
        return feedback_reader.read() if feedback_reader else fresh_state(client, mode)

    check_camera()
    before = read_robot() if client else None
    if client:
        validate_capture_state(before, mode)
        authority = capture_authority(before)
        if authority[0] == "lease" and authority[1] and authority[2] != owner:
            raise RuntimeError("another controller owns the robot; finish teaching before capture")

    def check_robot():
        current = read_robot()
        validate_capture_state(current, mode)
        for key in ("frames", "joint_names"):
            if current[key] != before[key]:
                raise RuntimeError(
                    "robot coordinate configuration or joint identity changed during capture"
                )
        if (current.get("physical_teach") or {}).get("generation") != (
            before.get("physical_teach") or {}
        ).get("generation"):
            raise RuntimeError("physical teaching state changed during capture")
        if capture_authority(current) != authority:
            raise RuntimeError("control ownership changed during capture")
        distance, angle = pose_distance(before["tcp_pose"], current["tcp_pose"])
        if distance > 0.0003 or angle > 0.003:
            raise RobotNotStationary("robot moved during capture")
        return current

    first = reader.read(timeout_s=2, max_age_s=0.25)
    first_observation = observe(first.image) if observe else None
    until = time.monotonic() + 0.5
    while time.monotonic() < until:
        if cancel.wait(0.02):
            raise RuntimeError("capture cancelled")
        if client:
            check_robot()
    frame = reader.read(after_sequence=first.sequence, timeout_s=2, max_age_s=0.25)
    if frame.connection_id != first.connection_id:
        raise RuntimeError("camera connection changed during capture")
    observation = observe(frame.image) if observe else None
    after = check_robot() if client else None
    check_camera()
    if cancel.is_set():
        raise RuntimeError("capture cancelled")
    return frame, before, after, first_observation, observation
