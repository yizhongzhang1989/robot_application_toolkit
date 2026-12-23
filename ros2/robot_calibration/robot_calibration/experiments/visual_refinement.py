"""Bounded optical refinement of already observed, empty-tool calibration poses."""

import copy
import json
from pathlib import Path

import cv2
import numpy as np
from industry_cv import bounded_camera_correction, estimate_board_pose
from robot_application_toolkit.tool_geometry import pose_matrix
from scipy.spatial.transform import Rotation

from .acquisition import AcquisitionFault, ObservationRejected, Sampler, pose_distance


def optical_distance(current_board_to_camera, target_board_to_camera):
    current, target = map(
        np.linalg.inv,
        map(
            np.asarray,
            (
                current_board_to_camera,
                target_board_to_camera,
            ),
        ),
    )
    return float(np.linalg.norm(current[:3, 3] - target[:3, 3])), float(
        np.linalg.norm(cv2.Rodrigues(current[:3, :3].T @ target[:3, :3])[0])
    )


def corrected_pose(current_pose, correction, nominal_pose, plan, *, command_pose=None):
    current = pose_matrix(current_pose)
    # Integrate optical error into the last setpoint. Resetting the setpoint to
    # encoder FK each iteration reintroduces the static following error.
    command = current if command_pose is None else pose_matrix(command_pose)
    matrix = current @ np.asarray(correction["tcp_delta"]) @ np.linalg.inv(current) @ command
    pose = {
        "position": matrix[:3, 3].tolist(),
        "orientation": Rotation.from_matrix(matrix[:3, :3]).as_quat().tolist(),
    }
    if any(
        v < lo or v > hi
        for v, lo, hi in zip(
            pose["position"],
            plan["workspace_min"],
            plan["workspace_max"],
            strict=True,
        )
    ):
        raise AcquisitionFault("visual correction outside acquisition workspace")
    distance, angle = pose_distance(pose, nominal_pose)
    if distance > 0.006 or angle > 0.035:
        raise AcquisitionFault("visual correction exceeds total excursion from nominal pose")
    return pose


class VisualRefinementSampler(Sampler):
    owner = "station_visual_calibration"

    def __init__(self, robot, cameras, toolkit, plan, directory, *, overview=None):
        solution = json.loads(Path(plan["visual_solution"]).read_text())
        if (
            solution["frames"] != plan["frames"]
            or solution["pattern_sha256"] != toolkit.config_sha256
        ):
            raise ValueError("visual reference coordinate or board configuration differs")
        self.intrinsics = solution["wrist_intrinsics"]
        self.mount = solution["hand_eye"]["cam2end_matrix"]
        self.references = plan["visual_targets"]
        self.gain = plan.get("visual_gain", 0.7)
        self.iterations = plan.get("visual_iterations", 7)
        self.update_mode = plan.get("visual_update_mode", "measured")
        if self.update_mode not in ("measured", "integrated", "hybrid"):
            raise ValueError("unknown visual setpoint update mode")
        if (
            not 0.2 <= self.gain <= 1
            or type(self.iterations) is not int
            or not 3 <= self.iterations <= 32
        ):
            raise ValueError("invalid visual refinement gain or iteration bound")
        for entry in plan["waypoints"]:
            target = self.references[entry["id"]]["board_to_camera"]
            bounded_camera_correction(
                target, target, self.mount, translation_limit_m=0.002, rotation_limit_rad=0.015
            )
        super().__init__(robot, cameras, toolkit, plan, directory, overview=overview)
        self.report["visual_refinement"] = []

    def correction_policy(self, entry, distance, angle):
        """Select bounded correction behavior; experiment subclasses may specialize it."""
        fine = self.update_mode == "hybrid" and distance <= 0.0006 and angle <= 0.003
        return {
            "phase": "fine_integrated" if fine else self.update_mode,
            "integrate": self.update_mode == "integrated" or fine,
            "gain": min(self.gain, 0.25) if fine else self.gain,
            "translation_limit_m": 0.0002 if fine else 0.002,
            "rotation_limit_rad": 0.001 if fine else 0.015,
        }

    def capture(self, entry, attempt=0):
        target = self.references[entry["id"]]["board_to_camera"]
        pose = copy.deepcopy(entry["pose"])
        stable = 0
        for iteration in range(self.iterations):
            observation_entry = {"id": f"{entry['id']}-i{iteration:02}", "pose": pose}
            for retry in range(4):
                try:
                    super().capture(observation_entry, retry)
                    break
                except ObservationRejected as exc:
                    self.report.setdefault("rejected_observations", []).append(
                        {
                            "id": observation_entry["id"],
                            "attempt": retry,
                            "reason": str(exc),
                        }
                    )
                    self.save()
                    if retry == 3:
                        raise AcquisitionFault(
                            "visual refinement could not obtain stable observation"
                        ) from exc
            sample = self.report["samples"][-1]
            observation = sample["cameras"]["wrist"]["observation"]
            if observation["image_size"] != self.intrinsics["image_size"]:
                raise AcquisitionFault("camera image size differs from calibration")
            fitted = estimate_board_pose(
                observation,
                self.intrinsics["camera_matrix"],
                self.intrinsics["distortion_coefficients"],
            )
            if fitted["reprojection_rms_px"] >= 1:
                raise AcquisitionFault("visual refinement board pose is ambiguous")
            distance, angle = optical_distance(fitted["board_to_camera"], target)
            row = {
                "id": entry["id"],
                "iteration": iteration,
                "camera_position_error_m": distance,
                "camera_angle_error_rad": angle,
                "board_to_camera": fitted["board_to_camera"],
                "sample_id": sample["id"],
                "converged": False,
                "scope": "relative optical camera pose; suction TCP and physical contact unverified",
            }
            self.report["visual_refinement"].append(row)
            self.save()
            print(
                entry["id"],
                "optical error",
                round(distance * 1000, 3),
                "mm",
                round(np.degrees(angle), 3),
                "deg",
                flush=True,
            )
            if distance < 0.00015 and angle < 0.0015:
                stable += 1
                if stable >= 2:
                    row["converged"] = True
                    self.save()
                    return
                continue  # Independent later image, without another movement.
            stable = 0
            policy = self.correction_policy(entry, distance, angle)
            correction = bounded_camera_correction(
                fitted["board_to_camera"],
                target,
                self.mount,
                gain=policy["gain"],
                translation_limit_m=policy["translation_limit_m"],
                rotation_limit_rad=policy["rotation_limit_rad"],
                correct_rotation=policy.get("correct_rotation", True),
            )
            row["update_phase"] = policy["phase"]
            if (
                correction["unscaled_translation_m"] > 0.004
                or correction["unscaled_rotation_rad"] > 0.025
            ):
                raise AcquisitionFault("visual disagreement exceeds local correction bounds")
            if iteration == self.iterations - 1:
                break
            pose = corrected_pose(
                sample["after"]["tcp_pose"],
                correction,
                entry["pose"],
                self.plan,
                command_pose=pose if policy["integrate"] else None,
            )
            row["correction"] = correction
            row["command_pose"] = pose
            self.save()
            self.move(pose, observation_entry["id"] + ":correct")
        raise AcquisitionFault("optical refinement did not converge within bounded iterations")
