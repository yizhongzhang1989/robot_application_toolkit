"""Explicit, bounded spring-contact observations for camera-frame TCP calibration.

This does not enable, change gripper output, install a TCP, or infer suction.
Only a visual stop belonging to this session permits automatic retraction.
"""

import copy
import hashlib
import json
import math
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np
from industry_cv import track_patch_translation
from robot_application_toolkit.tool_geometry import pose_matrix

from .acquisition import AcquisitionFault, Sampler, pose_distance
from .contact_evidence import qualify_contact


def probe_direction(pose, config):
    if config.get("approach_mode", "base_z") == "base_z":
        return np.array([0.0, 0.0, -1.0])
    direction = pose_matrix(pose)[:3, 2]
    if direction[2] > -math.cos(0.45):
        raise ValueError("tool-axis probe must point downward within 0.45 rad of base -Z")
    return direction


def validate_contact_plan(plan):
    config = plan["contact"]
    if config.get("additional_hold_origin", "measured") not in ("measured", "commanded"):
        raise ValueError("unsupported additional hold origin")
    steps = config.get("additional_hold_steps_m", [])
    if (
        not isinstance(steps, list)
        or len(steps) > 2
        or any(not math.isfinite(step) or not 0 < step <= 0.00025 for step in steps)
        or sum(steps) > 0.0005
    ):
        raise ValueError("additional holds permit at most two steps of at most 0.25 mm")
    if steps and (
        config.get("approach_mode") != "tool_axis"
        or config.get("retraction_only")
        or config.get("verified_compression_direction", config.get("compression_direction"))
        not in (-1, 1)
    ):
        raise ValueError("additional holds require a verified direction and tool-axis approach")
    if config.get("approach_mode", "base_z") not in ("base_z", "tool_axis"):
        raise ValueError("unsupported contact approach mode")
    if config.get("approach_mode") == "tool_axis" and config["stroke_m"] > 0.01:
        raise ValueError("tool-axis contact stroke must not exceed 10 mm")
    if config.get("preview_resampling", "linear") not in ("linear", "area"):
        raise ValueError("unsupported spring preview resampling")
    if config.get("compression_direction", 1) not in (-1, 0, 1):
        raise ValueError("compression direction must be a sign or zero for discovery")
    if config.get("verified_compression_direction") is not None and config[
        "verified_compression_direction"
    ] not in (-1, 1):
        raise ValueError("verified compression direction must be a nonzero sign")
    if type(config.get("retraction_only", False)) is not bool:
        raise ValueError("retraction_only must be boolean")
    if type(config.get("trigger_samples", 2)) is not int or config.get(
        "trigger_samples", 2
    ) not in (1, 2):
        raise ValueError("contact stopping confirmation must use one or two new frames")
    size = np.asarray(config["image_size"])
    if size.shape != (2,) or not np.isfinite(size).all() or np.any(size < 64):
        raise ValueError("invalid spring observation image size")
    if np.any(size != np.rint(size)):
        raise ValueError("integer image dimensions required")
    verification_rois = config.get("fixed_verification_rois", [])
    if not isinstance(verification_rois, list) or len(verification_rois) > 2:
        raise ValueError("at most two additional fixed reference regions are supported")
    regions = [(key, config[key]) for key in ("moving_roi", "fixed_roi")]
    regions.extend(("fixed_verification_roi", roi) for roi in verification_rois)
    for key, definition in regions:
        roi = np.asarray(definition)
        if roi.shape != (4,) or not np.isfinite(roi).all() or np.any(roi != np.rint(roi)):
            raise ValueError("integer spring ROI required")
        x0, y0, x1, y1 = roi
        bottom_margin = 22 if key == "moving_roi" else 6
        if (
            not 6 <= x0 < x1 <= size[0] - 6
            or not bottom_margin <= y0 < y1 <= size[1] - bottom_margin
        ):
            raise ValueError("spring ROI lacks search margin")
    fixed_definitions = [config["fixed_roi"], *verification_rois]
    if len({tuple(roi) for roi in fixed_definitions}) != len(fixed_definitions):
        raise ValueError("fixed reference regions must be distinct")
    for key, low, high in (
        ("stroke_m", 0, 0.04),
        ("speed_m_s", 0, 0.001),
        ("trigger_px", 1, 4),
        ("ceiling_px", 6, 12),
    ):
        value = config[key]
        if not math.isfinite(value) or not low < value <= high:
            raise ValueError("invalid contact " + key)
    if config["ceiling_px"] - config["trigger_px"] < 4:
        raise ValueError("insufficient visual stopping margin")
    clearance_z = config.get("rotation_clearance_z")
    if clearance_z is not None and (
        not math.isfinite(clearance_z)
        or not plan["workspace_min"][2] <= clearance_z <= plan["workspace_max"][2]
        or any(entry["pose"]["position"][2] > clearance_z for entry in plan["waypoints"])
    ):
        raise ValueError("rotation clearance must bound all near-surface observation poses")
    if plan.get("overview_device") is None:
        raise ValueError("contact experiment requires external observation")
    if config.get("retraction_only"):
        if config["stroke_m"] > 0.01 or len(plan["waypoints"]) != 1:
            raise ValueError("retraction must be a single bounded upward movement")
        if pose_distance(plan["waypoints"][0]["pose"], plan["start"]) != (0.0, 0.0):
            raise ValueError("retraction cannot reposition before lifting")
        path = Path(config["retraction_reference_image"])
        if hashlib.sha256(path.read_bytes()).hexdigest() != config["retraction_reference_sha256"]:
            raise ValueError("free spring retraction reference changed")
    # Tool-axis probing is an explicit short, downward, constant-orientation line.
    # Convex workspace bounds apply to every coordinate of its full endpoint.
    for entry in plan["waypoints"]:
        endpoint = np.asarray(entry["pose"]["position"]) + config["stroke_m"] * probe_direction(
            entry["pose"], config
        ) * (-1 if config.get("retraction_only") else 1)
        if np.any(endpoint < plan["workspace_min"]) or np.any(endpoint > plan["workspace_max"]):
            raise ValueError("contact stroke outside workspace")
    return config


def spring_observation(reference, image, config):
    moving = track_patch_translation(reference, image, config["moving_roi"], [-6, -20, 6, 20])
    fixed = track_patch_translation(reference, image, config["fixed_roi"], [-5, -5, 5, 5])
    verification = [
        track_patch_translation(reference, image, roi, [-5, -5, 5, 5])
        for roi in config.get("fixed_verification_rois", [])
    ]
    fixed_regions = [fixed, *verification]
    if any(v["at_search_boundary"] for v in (moving, *fixed_regions)):
        raise AcquisitionFault("spring tracker reached search boundary")
    if moving["score"] < 0.8 or moving["peak_gap"] < 0.05:
        raise AcquisitionFault("moving spring appearance is ambiguous")
    if any(v["score"] < 0.8 or math.hypot(*v["translation_px"]) > 1.5 for v in fixed_regions):
        raise AcquisitionFault("camera or fixed tool reference changed")
    if any(
        np.linalg.norm(np.asarray(v["translation_px"]) - fixed["translation_px"]) > 1
        for v in verification
    ):
        raise AcquisitionFault("fixed tool reference regions disagree")
    delta = np.asarray(moving["translation_px"]) - fixed["translation_px"]
    direction = config.get("compression_direction", 1)
    amount = direction * delta[1] if direction else abs(delta[1])
    if abs(delta[0]) > 3 or amount < -1.5:
        raise AcquisitionFault("spring motion disagrees with observed compression axis")
    if amount >= config["ceiling_px"]:
        raise AcquisitionFault("visual spring compression ceiling reached")
    return {
        "compression_px": float(amount),
        "relative_translation_px": delta.tolist(),
        "moving": moving,
        "fixed": fixed,
        "fixed_verifications": verification,
        "scope": "relative appearance; compression distance not yet calibrated",
    }


def additional_hold_skip_reason(held, config):
    """Require stable, signed contact and visual margin before any extra press."""
    tail = held[-3:]
    if len(tail) != 3 or len({row.get("sequence") for row in tail}) != 3:
        return "three distinct held observations required"
    direction = config.get("verified_compression_direction", config.get("compression_direction"))
    amounts = []
    for row in tail:
        spring, state = row.get("spring") or {}, row.get("after") or {}
        signed = spring.get("relative_translation_px", [math.nan, math.nan])[1]
        if (
            row.get("error")
            or direction not in (-1, 1)
            or not math.isfinite(signed)
            or signed * direction < config["trigger_px"]
            or state.get("mode") != "idle"
            or np.linalg.norm(state.get("velocities", [math.inf])) >= 0.005
        ):
            return "persistent signed contact and stopped feedback required"
        amounts.append(signed * direction)
    if max(amounts) > config["ceiling_px"] - 2:
        return "less than two pixels of compression stopping margin"
    if max(amounts) - min(amounts) > 0.25 or any(
        distance > bound
        for row in tail[:-1]
        for distance, bound in zip(
            pose_distance(row["after"]["tcp_pose"], tail[-1]["after"]["tcp_pose"]),
            (0.0002, 0.002),
        )
    ):
        return "held spring appearance or measured pose is not stable"
    return None


def additional_hold_target(top, current, step, direction, plan, *, command_pose=None):
    """Keep every additional press inside the original probe stroke/workspace."""
    direction = np.asarray(direction)
    if pose_distance(top, current)[1] > 0.005:
        raise AcquisitionFault("tool orientation changed before additional hold")
    origin = current if command_pose is None else command_pose
    if command_pose is not None and any(
        distance > bound for distance, bound in zip(pose_distance(current, origin), (0.0015, 0.01))
    ):
        raise AcquisitionFault("commanded hold is too far from measured pose")
    target = copy.deepcopy(origin)
    target["position"] = (np.asarray(origin["position"]) + step * direction).tolist()
    excursion = np.asarray(target["position"]) - top["position"]
    depth = float(excursion @ direction)
    if (
        not 0 <= depth <= plan["contact"]["stroke_m"]
        or np.linalg.norm(excursion - depth * direction) > 0.001
        or np.any(np.asarray(target["position"]) < plan["workspace_min"])
        or np.any(np.asarray(target["position"]) > plan["workspace_max"])
    ):
        raise AcquisitionFault("additional hold exceeds original bounded probe path")
    return target


class ContactSampler(Sampler):
    owner = "station_contact_calibration"

    def __init__(self, robot, cameras, toolkit, plan, directory, *, overview=None):
        self.config = validate_contact_plan(plan)
        if overview is None:
            raise ValueError("external camera must be open before contact sampling")
        self._sequence = 0
        self._frame_count = 0
        self._phase_counts = {}
        self._raw_buffer = deque(maxlen=12)
        super().__init__(robot, cameras, toolkit, plan, directory, overview=overview)
        self.report["contacts"] = []
        self.report["contact_scope"] = "spring observation only; physical TCP remains unvalidated"
        self.report["raw_contact_observations"] = "contact/raw-frames.jsonl"
        self.report["spring_image_processing"] = {
            "image_size": self.config["image_size"],
            "resampling": self.config.get("preview_resampling", "linear"),
            "contact_source_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        }
        (self.directory / "contact").mkdir()

    def save_raw(self, row, image):
        name = f"raw-{row['sequence']:08}.png"
        if not cv2.imwrite(str(self.directory / "contact" / name), image):
            raise AcquisitionFault("failed to save full-resolution contact frame")
        with (self.directory / "contact" / "raw-frames.jsonl").open("a") as output:
            output.write(json.dumps({**row, "image": "contact/" + name}) + "\n")

    def move(self, pose, label):
        current = self.state()["tcp_pose"]
        clearance_z = self.config.get("rotation_clearance_z")
        if clearance_z is not None and pose_distance(current, pose)[1] > 0.005:
            clearance = copy.deepcopy(current)
            clearance["position"][2] = clearance_z
            if current["position"][2] < clearance_z - 0.001:
                super().move(clearance, label + ":clearance")
            orient = copy.deepcopy(pose)
            orient["position"][2] = clearance_z
            super().move(orient, label + ":orient_at_clearance")
            return super().move(pose, label + ":approach")
        if (
            pose_distance(current, pose)[1] > 0.005
            and pose["position"][2] > current["position"][2] + 0.001
        ):
            clearance = copy.deepcopy(current)
            clearance["position"][2] = pose["position"][2]
            super().move(clearance, label + ":clearance")
        return super().move(pose, label)

    def flush_raw(self):
        # Full-resolution PNG encoding happens after motion has stopped. Retain
        # the last twelve descent frames in bounded memory, not a blocking writer
        # in the compression-monitoring loop.
        while self._raw_buffer:
            self.save_raw(*self._raw_buffer.popleft())

    def run(self):
        try:
            super().run()
        finally:
            # Parent cleanup stops/relinquishes our lease before writing evidence.
            try:
                self.flush_raw()
            except Exception as exc:
                self.report.update(status="recording_failed", recording_error=str(exc))
                self.save()
                raise

    def snapshot(self, label, reference=None):
        before = self.state()
        frame = self.cameras["wrist"].read(
            after_sequence=self._sequence, timeout_s=0.4, max_age_s=0.2
        )
        if frame.sequence <= self._sequence:
            raise AcquisitionFault("contact camera sequence did not advance")
        self._sequence = frame.sequence
        interpolation = {
            "linear": cv2.INTER_LINEAR,
            "area": cv2.INTER_AREA,
        }[self.config.get("preview_resampling", "linear")]
        image = cv2.resize(
            frame.image, tuple(self.config["image_size"]), interpolation=interpolation
        )
        after = self.state()
        name = f"frame-{self._frame_count:05}.jpg"
        self._frame_count += 1
        error = None
        try:
            observation = (
                None if reference is None else spring_observation(reference, image, self.config)
            )
        except (AcquisitionFault, ValueError) as exc:
            observation, error = None, str(exc)
        if not cv2.imwrite(
            str(self.directory / "contact" / name), image, [cv2.IMWRITE_JPEG_QUALITY, 95]
        ):
            raise AcquisitionFault("failed to save contact observation")
        row = {
            "label": label,
            "image": "contact/" + name,
            "sequence": frame.sequence,
            "received_at_unix": frame.received_at_unix,
            "received_monotonic": frame.received_monotonic,
            "before": before,
            "after": after,
            "spring": observation,
            "error": error,
            "timestamp_scope": "host receipt; exposure time unavailable",
        }
        phase_count = self._phase_counts.get(label, 0) + 1
        self._phase_counts[label] = phase_count
        if after["mode"] == "idle" and (
            label.endswith(":free")
            or label.endswith(":returned")
            or (label.endswith(":held") and phase_count in (1, 8))
        ):
            fixed = self.cameras["fixed"].read(timeout_s=0.4, max_age_s=0.2)
            fixed_name = f"fixed-{frame.sequence:08}.png"
            if not cv2.imwrite(str(self.directory / "contact" / fixed_name), fixed.image):
                raise AcquisitionFault("failed to save independent fixed-camera contact view")
            row["fixed_camera"] = {
                "image": "contact/" + fixed_name,
                "sequence": fixed.sequence,
                "received_at_unix": fixed.received_at_unix,
                "received_monotonic": fixed.received_monotonic,
                "timestamp_scope": "separate host receipt; not synchronized exposure",
            }
            external = self.overview.read(timeout_s=0.4, max_age_s=0.4)
            external_name = f"overview-{frame.sequence:08}.png"
            if not cv2.imwrite(str(self.directory / "contact" / external_name), external.image):
                raise AcquisitionFault("failed to save external contact view")
            row["overview_camera"] = {
                "image": "contact/" + external_name,
                "sequence": external.sequence,
                "image_size": list(external.image.shape[1::-1]),
                "received_at_unix": external.received_at_unix,
                "received_monotonic": external.received_monotonic,
                "timestamp_scope": "separate host receipt; not synchronized exposure",
            }
        with (self.directory / "contact" / "frames.jsonl").open("a") as output:
            output.write(json.dumps(row) + "\n")
        if label.endswith(":descent"):
            self._raw_buffer.append((row, frame.image))
        elif after["mode"] == "idle" and any(
            label.endswith(":" + stage) for stage in ("free", "held", "returned")
        ):
            self.save_raw(row, frame.image)
        if error:
            raise AcquisitionFault(error)
        return image, row

    def monitored_move(self, pose, label, reference, *, descent, speed_m_s=None):
        if any(
            v < lo or v > hi
            for v, lo, hi in zip(
                pose["position"], self.plan["workspace_min"], self.plan["workspace_max"]
            )
        ):
            raise AcquisitionFault("contact move outside workspace")
        previous_id = (self.state().get("motion") or {}).get("id")
        record = {"id": label, "target": pose, "descent": descent, "request_status": "submitting"}
        self.report["moves"].append(record)
        self.save()
        submitted_at = time.monotonic()
        try:
            motion = self.robot.movel(
                pose,
                speed=speed_m_s
                if speed_m_s is not None
                else self.config["speed_m_s"]
                if descent
                else 0.004,
                angular_speed=0.04,
            )
        except Exception as exc:
            record.update(
                request_status="not_confirmed",
                request_error=str(exc),
                request_s=time.monotonic() - submitted_at,
            )
            self.save()
            raise
        record.update(
            command=motion, request_status="accepted", request_s=time.monotonic() - submitted_at
        )
        self.save()
        acknowledge = time.monotonic() + 0.6
        deadline = time.monotonic() + motion["duration"] + 32
        consecutive = 0
        stable_since, stable_pose = None, None
        while time.monotonic() < deadline:
            _, row = self.snapshot(label, reference)
            state = row["after"]
            observed_motion = (state.get("motion") or {}).get("id")
            if observed_motion == previous_id and time.monotonic() < acknowledge:
                continue
            result = self.robot.motion(motion["id"])
            if observed_motion != motion["id"] or result["status"] not in (
                "queued",
                "running",
                "succeeded",
            ):
                record.update(
                    final_result=result,
                    observed_motion_id=observed_motion,
                    measured_pose=state.get("tcp_pose"),
                )
                self.save()
                raise AcquisitionFault("contact movement interrupted; no recovery movement")
            amount = row["spring"]["compression_px"]
            consecutive = consecutive + 1 if amount >= self.config["trigger_px"] else 0
            if descent and consecutive >= self.config.get("trigger_samples", 2):
                self.robot.stop()
                record.update(
                    visual_contact_stop=True,
                    expected_stop_status="succeeded"
                    if result["status"] == "succeeded"
                    else "cancelled",
                    contact=row,
                    final_result=self.robot.motion(motion["id"]),
                )
                self.save()
                return record
            delta, angle = pose_distance(pose, state["tcp_pose"])
            eligible = (
                (descent or not self.plan.get("require_goal_success", False))
                and result.get("progress", 0) >= 1
                and delta < 0.0025
                and angle < 0.02
                and np.linalg.norm(state["velocities"]) < 0.005
            )
            if eligible:
                if stable_pose is None or any(
                    a > b
                    for a, b in zip(pose_distance(stable_pose, state["tcp_pose"]), (0.00015, 0.001))
                ):
                    stable_since, stable_pose = time.monotonic(), copy.deepcopy(state["tcp_pose"])
                elif time.monotonic() - stable_since >= 0.7:
                    self.robot.stop()
                    record.update(
                        visual_contact_stop=False,
                        observation_stop=True,
                        measured_pose=state["tcp_pose"],
                    )
                    self.save()
                    return record
            else:
                stable_pose, stable_since = None, None
            if result["status"] == "succeeded":
                if delta > 0.0015 or angle > 0.01:
                    raise AcquisitionFault("probe arrival outside experiment bound")
                record.update(visual_contact_stop=False, final_result=result)
                self.save()
                return record
            time.sleep(0.06)
        raise AcquisitionFault("contact movement timed out")

    def confirm_owned_hold(self, movement):
        state = self.state()
        if state["mode"] != "idle" or state["motion"]["id"] != movement["command"]["id"]:
            raise AcquisitionFault("probe hold not acknowledged; no further movement")
        expected = movement.get(
            "expected_stop_status", "cancelled" if movement.get("observation_stop") else "succeeded"
        )
        if self.robot.motion(movement["command"]["id"])["status"] != expected:
            raise AcquisitionFault("unexpected probe stop result; no further movement")
        return state

    def additional_holds(self, entry, outcome, top, direction, reference, movement):
        steps = self.config.get("additional_hold_steps_m", [])
        if not steps:
            return
        levels = outcome["static_compression_levels"] = [
            {"id": "initial", "held": outcome["held"], "additional_step_m": 0.0}
        ]
        for index, step in enumerate(steps, 1):
            state = self.confirm_owned_hold(movement)
            reason = additional_hold_skip_reason(levels[-1]["held"], self.config)
            if reason:
                outcome["additional_holds_skipped"] = reason
                self.save()
                return
            if any(
                value > bound
                for value, bound in zip(
                    pose_distance(state["tcp_pose"], levels[-1]["held"][-1]["after"]["tcp_pose"]),
                    (0.0002, 0.002),
                )
            ):
                raise AcquisitionFault("held pose changed before additional press")
            origin = self.config.get("additional_hold_origin", "measured")
            commanded = state.get("target_tcp_pose") if origin == "commanded" else None
            if origin == "commanded" and commanded is None:
                raise AcquisitionFault("controller does not provide commanded TCP hold state")
            target = additional_hold_target(
                top, state["tcp_pose"], step, direction, self.plan, command_pose=commanded
            )
            level = {
                "id": f"s{index:02}",
                "additional_step_m": step,
                "origin": origin,
                "command_pose_before": commanded,
                "held": [],
            }
            levels.append(level)
            outcome["phase"] = "additional_press"
            self.save()
            movement = self.monitored_move(
                target,
                entry["id"] + f":press{index:02}",
                reference,
                descent=False,
                speed_m_s=0.0001,
            )
            level["movement"] = movement
            time.sleep(0.75)
            self.confirm_owned_hold(movement)
            outcome["phase"] = "additional_held"
            for _ in range(8):
                _, row = self.snapshot(entry["id"] + f"_s{index:02}:held", reference)
                level["held"].append(row)
                time.sleep(0.1)
            self.confirm_owned_hold(movement)
            self.save()

    def capture(self, entry, attempt=0):
        # A stop command can return before its ROS mode acknowledgement. Obtain
        # the free reference only after holding, with a drained image pipeline.
        deadline = time.monotonic() + 1
        while self.state()["mode"] != "idle":
            if time.monotonic() >= deadline:
                raise AcquisitionFault("hold not acknowledged before contact observation")
            time.sleep(0.02)
        time.sleep(0.5)
        if self.config.get("retraction_only"):
            reference = cv2.imread(self.config["retraction_reference_image"])
            if reference is None or list(reference.shape[1::-1]) != self.config["image_size"]:
                raise AcquisitionFault("invalid original free-spring reference")
            _, before = self.snapshot(entry["id"] + ":before_retraction", reference)
            top = copy.deepcopy(self.state()["tcp_pose"])
            top["position"] = (
                np.asarray(top["position"])
                - self.config["stroke_m"] * probe_direction(top, self.config)
            ).tolist()
            self.monitored_move(top, entry["id"] + ":retract", reference, descent=False)
            returned = []
            for _ in range(3):
                _, row = self.snapshot(entry["id"] + ":returned", reference)
                if abs(row["spring"]["compression_px"]) > 1.5:
                    raise AcquisitionFault(
                        "spring did not match original free reference after lifting"
                    )
                returned.append(row)
            self.report["retraction"] = {
                "before": before,
                "returned": returned,
                "scope": "explicit new upward verification experiment; not continuation of failed descent",
            }
            self.save()
            print(entry["id"], "spring return verified", flush=True)
            return
        top = copy.deepcopy(self.state()["tcp_pose"])
        # Retain incomplete attempts too: a camera failure during retraction
        # must not erase already recorded trigger/held evidence from the report.
        outcome = {
            "id": entry["id"],
            "phase": "free_reference",
            "visual_stop": False,
            "contact_observed": False,
            "held": [],
            "returned": [],
        }
        self.report["contacts"].append(outcome)
        self.save()
        reference, _ = self.snapshot(entry["id"] + ":free")
        for _ in range(3):
            _, row = self.snapshot(entry["id"] + ":free_check", reference)
            if abs(row["spring"]["compression_px"]) > 1:
                raise AcquisitionFault("free spring observation not stable")
        bottom = copy.deepcopy(top)
        direction = probe_direction(top, self.config)
        bottom["position"] = (
            np.asarray(top["position"]) + self.config["stroke_m"] * direction
        ).tolist()
        outcome["approach_direction_base"] = direction.tolist()
        outcome["phase"] = "descent"
        descent = self.monitored_move(bottom, entry["id"] + ":descent", reference, descent=True)
        outcome.update(visual_stop=descent["visual_contact_stop"], phase="held")
        for _ in range(8):
            _, row = self.snapshot(entry["id"] + ":held", reference)
            outcome["held"].append(row)
            time.sleep(0.1)
        self.confirm_owned_hold(descent)
        self.additional_holds(entry, outcome, top, direction, reference, descent)
        outcome["phase"] = "retraction"
        self.monitored_move(top, entry["id"] + ":retract", reference, descent=False)
        outcome["phase"] = "return_verification"
        for _ in range(3):
            _, row = self.snapshot(entry["id"] + ":returned", reference)
            if abs(row["spring"]["compression_px"]) > 1.5:
                raise AcquisitionFault("spring did not return after retraction")
            outcome["returned"].append(row)
        outcome["phase"] = "complete"
        outcome["qualification"] = qualify_contact(outcome, self.config)
        outcome["contact_observed"] = outcome["qualification"]["qualified"]
        self.save()
        self.flush_raw()
        print(entry["id"], "contact", outcome["contact_observed"], "returned", True, flush=True)
        if not outcome["contact_observed"]:
            raise AcquisitionFault(
                "visual stop was not confirmed during hold; retracted"
                if outcome["visual_stop"]
                else "no contact within bounded stroke; retracted without extending search"
            )
