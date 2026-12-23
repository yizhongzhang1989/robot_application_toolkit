"""Time-paired display observations; no commands or calibration acceptance decisions."""

import copy
import math
import threading
import time
from collections import deque

import numpy as np
from robot_calibration.geometry import pose_matrix
from scipy.spatial.transform import Rotation, Slerp


class PoseHistory:
    """Bounded measured feedback history, with no extrapolation across gaps or frames."""

    def __init__(self):
        self.condition = threading.Condition()
        self.samples = {}

    def clear(self, robot_id):
        with self.condition:
            self.samples.pop(robot_id, None)
            self.condition.notify_all()

    def add(self, robot_id, state, *, received_at):
        age = state.get("feedback_age")
        if not isinstance(age, (int, float)) or not 0 <= age < 0.2:
            self.clear(robot_id)
            return
        # feedback_age already includes time in the ROS client cache. Pair using
        # estimated feedback time, not the later HTTP/render or detector time.
        stamp = received_at - age
        if not math.isfinite(stamp) or not state.get("tcp_pose"):
            self.clear(robot_id)
            return
        item = (stamp, copy.deepcopy(state["tcp_pose"]), copy.deepcopy(state["frames"]))
        with self.condition:
            samples = self.samples.setdefault(robot_id, deque(maxlen=256))
            if samples and (samples[-1][2] != item[2] or stamp < samples[-1][0] - 0.005):
                samples.clear()
            if not samples or stamp > samples[-1][0]:
                samples.append(item)
            self.condition.notify_all()

    def at(self, robot_id, stamp, frames, *, timeout=0.12, max_gap=0.12):
        deadline = time.monotonic() + timeout
        with self.condition:
            while True:
                samples = list(self.samples.get(robot_id, ()))
                for before, after in zip(samples, samples[1:]):
                    if before[0] <= stamp <= after[0]:
                        if before[2] != frames or after[2] != frames:
                            raise ValueError("robot frames changed around the image timestamp")
                        if after[0] - before[0] > max_gap:
                            raise ValueError("robot feedback gap around the image timestamp")
                        fraction = (stamp - before[0]) / (after[0] - before[0])
                        positions = np.asarray([before[1]["position"], after[1]["position"]])
                        rotations = Rotation.from_quat(
                            [before[1]["orientation"], after[1]["orientation"]]
                        )
                        pose = dict(
                            position=(
                                (1 - fraction) * positions[0] + fraction * positions[1]
                            ).tolist(),
                            orientation=Slerp([0, 1], rotations)(fraction).as_quat().tolist(),
                        )
                        return pose, [before[0], after[0]]
                remaining = deadline - time.monotonic()
                if remaining <= 0 or (samples and samples[0][0] > stamp):
                    raise ValueError("no paired robot feedback for the image timestamp")
                self.condition.wait(remaining)


def board_observation(session, solution, observation, *, stamp, sequence, history):
    """Freeze one optical measurement in its reference frame, independent of later motion."""
    matrix = np.asarray(observation["pose"]["board_to_camera"])
    parent = "camera/" + session["camera_id"]
    bracket = None
    if session["calibration_mode"] != "intrinsic":
        handeye = solution.get("handeye")
        if not handeye:
            raise ValueError("hand-eye calibration is required to localize the observation")
        parent = f"robot/{session['robot_id']}/base"
        if session["calibration_mode"] in {"eye_in_hand", "scara_eye_in_hand"}:
            pose, bracket = history.at(session["robot_id"], stamp, session["frames"])
            matrix = pose_matrix(pose) @ np.asarray(handeye["cam2end_matrix"]) @ matrix
        else:
            matrix = np.linalg.inv(handeye["base2cam_matrix"]) @ matrix
    frame = "board/" + session["board_frame"] + "/observed"
    return dict(
        session_id=session["id"],
        camera_id=session["camera_id"],
        robot_id=session["robot_id"],
        frames=copy.deepcopy(session["frames"]),
        solution_id=solution["id"],
        timestamp=stamp,
        sequence=sequence,
        expires_unix=stamp + 0.5,
        robot_time_bracket=bracket,
        timestamp_scope="host image receipt paired with estimated robot feedback time; not exposure synchronization",
        edge=dict(
            parent=parent, child=frame, matrix=matrix.tolist(), source="live board observation"
        ),
        board=dict(
            id=session["board_frame"] + " 实时观测",
            frame=frame,
            points=observation.get("object_points_m", []),
        ),
    )
