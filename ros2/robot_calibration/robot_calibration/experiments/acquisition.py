"""Bounded, leased dual-camera sampling; importing this module never moves hardware."""

import copy
import hashlib
import json
import math
import re
import signal
import threading
import time
from pathlib import Path

import cv2
import numpy as np
from robot_application_toolkit.tool_geometry import pose_matrix

from .motion_guard import GuardFault, MotorVelocityGuard


class AcquisitionFault(RuntimeError):
    pass


class ObservationRejected(AcquisitionFault):
    pass


def validate_plan(plan):
    if plan.get("schema_version") != 1 or plan.get("purpose") != "camera_calibration":
        raise ValueError("unsupported acquisition plan")
    if plan.get("sampling_mode", "record_only") not in (
        "record_only",
        "visual_refinement",
        "contact_probe",
        "corner_contact",
        "marker_contact",
    ):
        raise ValueError("unknown calibration sampling mode")
    bounds = np.asarray([plan["workspace_min"], plan["workspace_max"]], dtype=float)
    if bounds.shape != (2, 3) or not np.isfinite(bounds).all() or np.any(bounds[0] >= bounds[1]):
        raise ValueError("invalid acquisition workspace")
    if not 0 < plan["speed_m_s"] <= 0.02 or not 0 < plan["angular_speed_rad_s"] <= 0.12:
        raise ValueError("invalid sampling speed")
    if not 0.5 <= plan.get("settle_s", 0.5) <= 10:
        raise ValueError("invalid camera settling interval")
    if not 0.7 <= plan.get("sampling_stable_s", 0.7) <= 10:
        raise ValueError("invalid stable observation interval")
    if type(plan.get("require_goal_success", False)) is not bool:
        raise ValueError("require_goal_success must be boolean")
    envelope = plan.get("stable_observation_envelope")
    if envelope is not None:
        if (
            plan.get("sampling_mode", "record_only") != "record_only"
            or plan.get("require_goal_success", False)
            or not isinstance(envelope, dict)
            or set(envelope) != {"position_m", "angle_rad"}
        ):
            raise ValueError("stable observation envelope requires ordinary measured-only sampling")
        for key, upper in (("position_m", 0.02), ("angle_rad", 0.05)):
            value = envelope[key]
            if (
                type(value) not in (int, float)
                or not math.isfinite(value)
                or not 0 < value <= upper
            ):
                raise ValueError("invalid stable observation envelope")
    if "hold_reference_revision" in plan and (
        type(plan["hold_reference_revision"]) is not int or plan["hold_reference_revision"] < 0
    ):
        raise ValueError("hold_reference_revision must be a nonnegative integer")
    limit = plan.get("motor_velocity_limit_rad_s")
    goal_wait = plan.get("goal_wait_timeout_s", 35.0)
    extended = plan.get("extended_settling")
    if "extended_settling" in plan:
        if (
            not isinstance(extended, dict)
            or set(extended) != {"goal_settle_time_s", "goal_timeout_s"}
            or plan.get("sampling_mode", "record_only") != "record_only"
            or plan.get("require_goal_success") is not True
            or type(limit) not in (int, float)
            or not 0 < limit <= 0.15
            or "goal_wait_timeout_s" not in plan
        ):
            raise ValueError("extended settling requires an explicit monitored record-only goal")
        dwell, timeout = extended["goal_settle_time_s"], extended["goal_timeout_s"]
        if (
            any(type(v) not in (int, float) or not math.isfinite(v) for v in (dwell, timeout))
            or not 30 < dwell <= 360
            or not dwell <= timeout <= 900
            or type(goal_wait) not in (int, float)
            or not math.isfinite(goal_wait)
            or not timeout < goal_wait <= timeout + 5
        ):
            raise ValueError("invalid finite extended settling window or goal wait timeout")
    if (
        type(goal_wait) not in (int, float)
        or not math.isfinite(goal_wait)
        or not 5 <= goal_wait <= (905 if extended is not None else 120)
        or (
            "goal_wait_timeout_s" in plan
            and (
                plan.get("sampling_mode", "record_only") != "record_only"
                or not plan.get("require_goal_success", False)
                or limit is None
            )
        )
    ):
        raise ValueError(
            "goal wait timeout requires monitored record-only goal success and 5..120 seconds"
        )
    post_stop = plan.get("post_stop_observation_s", 5.0)
    if (
        type(post_stop) not in (int, float)
        or not math.isfinite(post_stop)
        or not 5 <= post_stop <= 30
        or ("post_stop_observation_s" in plan and limit is None)
    ):
        raise ValueError("post-stop observation requires a motor monitor and 5..30 seconds")
    # An explicitly bounded, measured-only observation can use the separate
    # free-space commissioning envelope. Contact/precision plans retain 0.15.
    velocity_ceiling = 0.25 if envelope is not None else 0.15
    if limit is not None and (
        type(limit) not in (int, float)
        or not math.isfinite(limit)
        or not 0 < limit <= velocity_ceiling
    ):
        raise ValueError(
            f"motor velocity limit must be finite and within (0, {velocity_ceiling}] rad/s"
        )
    threads = plan.get("wrist_decoder_threads")
    if threads is not None and (type(threads) is not int or not 1 <= threads <= 64):
        raise ValueError("invalid wrist decoder thread count")
    overview_config = plan.get("overview_capture", {})
    if not isinstance(overview_config, dict) or set(overview_config) - {
        "width",
        "height",
        "fps",
        "exposure_100us",
        "focus_absolute",
    }:
        raise ValueError("unknown external camera capture setting")
    if overview_config and plan.get("overview_device") is None:
        raise ValueError("external camera settings require a device")
    if plan.get("overview_device") is not None:
        from industry_cv import USBCameraConfig

        USBCameraConfig(
            plan["overview_device"],
            **{k: v for k, v in overview_config.items() if k in ("width", "height", "fps")},
        )
    # Historical plans can be read/validated without enabling unsupported device
    # controls. The current capture runner separately rejects focus/exposure
    # experiments before opening any hardware.
    exposure = overview_config.get("exposure_100us")
    if exposure is not None and (type(exposure) is not int or exposure <= 0):
        raise ValueError("manual exposure must be a positive integer in 100us units")
    focus = overview_config.get("focus_absolute")
    if focus is not None and (type(focus) is not int or focus < 0):
        raise ValueError("manual focus must be a nonnegative device integer")
    quality = plan.get("overview_jpeg_quality", 75)
    if type(quality) is not int or not 50 <= quality <= 100:
        raise ValueError("external camera JPEG quality must be 50..100")
    if not plan["waypoints"] or len({p["id"] for p in plan["waypoints"]}) != len(plan["waypoints"]):
        raise ValueError("waypoints must have unique identities")
    minimum = plan.get("minimum_corners", 16)
    if type(minimum) is not int or minimum < 4:
        raise ValueError("minimum_corners must be an integer >=4")
    for entry in plan["waypoints"]:
        if not isinstance(entry["id"], str) or not re.fullmatch(
            r"[A-Za-z0-9_-]{1,80}", entry["id"]
        ):
            raise ValueError("waypoint identity must be a safe filename component")
        prediction = entry.get("predicted_observation_pose")
        if prediction is not None:
            if envelope is None:
                raise ValueError("predicted observation requires explicit measured-only sampling")
            pose_matrix(prediction)
            position = np.asarray(prediction["position"])
            if np.any(position < bounds[0]) or np.any(position > bounds[1]):
                raise ValueError("predicted observation outside acquisition workspace")
            if any(
                value > bound
                for value, bound in zip(pose_distance(entry["pose"], prediction), (0.05, 0.15))
            ):
                raise ValueError("predicted observation exceeds bounded command separation")
    for entry in [*plan["waypoints"], {"pose": plan["start"]}]:
        pose_matrix(entry["pose"])
        position = np.asarray(entry["pose"]["position"])
        if np.any(position < bounds[0]) or np.any(position > bounds[1]):
            raise ValueError("waypoint outside acquisition workspace")
    if plan.get("sampling_mode") == "contact_probe":
        from .contact import validate_contact_plan

        validate_contact_plan(plan)
    if plan.get("sampling_mode") in {"corner_contact", "marker_contact"}:
        from .corner_alignment import load_corner_inputs

        load_corner_inputs(plan)
    return plan


def pose_distance(a, b):
    ma, mb = pose_matrix(a), pose_matrix(b)
    return float(np.linalg.norm(ma[:3, 3] - mb[:3, 3])), float(
        np.linalg.norm(cv2.Rodrigues(ma[:3, :3].T @ mb[:3, :3])[0])
    )


def board_displacement(a, b):
    """Image displacement for common identified tag corners, never raw count alone."""
    if not a["found"] or not b["found"]:
        raise AcquisitionFault("board disappeared during capture")
    canonical = "corner_indices" in a or "corner_indices" in b
    key = "corner_indices" if canonical else "point_ids"
    if key not in a or key not in b:
        raise AcquisitionFault("incompatible board identity formats")
    ia, ib = a[key], b[key]
    common = sorted(set(ia) & set(ib))
    if len(common) < 3:
        raise AcquisitionFault("insufficient common board identities")
    pa = np.asarray(a["image_points"]).reshape(-1, 1 if canonical else 4, 2)
    pb = np.asarray(b["image_points"]).reshape(-1, 1 if canonical else 4, 2)
    if (
        len(pa) != len(ia)
        or len(pb) != len(ib)
        or len(set(ia)) != len(ia)
        or len(set(ib)) != len(ib)
    ):
        raise AcquisitionFault("invalid or duplicate board point identities")
    differences = np.concatenate([pa[ia.index(i)] - pb[ib.index(i)] for i in common])
    return float(np.median(np.linalg.norm(differences, axis=1)))


class Sampler:
    owner = "station_camera_calibration"

    def __init__(self, robot, cameras, toolkit, plan, directory, *, overview=None):
        self.robot, self.cameras, self.toolkit = robot, cameras, toolkit
        self.plan = validate_plan(plan)
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=False)
        self.cancel = threading.Event()
        self.failures = []
        self.owned = False
        self._telemetry_timestamp = None
        self.overview = overview
        self._overview_recorded_at = -math.inf
        self._enforce_hold_reference = False
        self.report = {"status": "created", "samples": [], "calibrated": False, "plan": plan}
        self.report["moves"] = []
        if overview is not None:
            (self.directory / "overview").mkdir()
            self.report["overview"] = {
                "log": "overview/frames.jsonl",
                "scope": "external observation; host receipt timestamps",
                "max_age_s": 0.4,
                "record_interval_s": 0.5,
                # Save before motion so recovery has the original controls even
                # if process termination prevents the camera's close callback.
                "exposure_at_start": copy.deepcopy(getattr(overview, "exposure_state", None)),
                "focus_at_start": copy.deepcopy(getattr(overview, "focus_state", None)),
            }
        self.report["plan_sha256"] = hashlib.sha256(
            json.dumps(plan, sort_keys=True).encode()
        ).hexdigest()
        limit = self.plan.get("motor_velocity_limit_rad_s")
        self.motor_guard = (
            MotorVelocityGuard(
                limit,
                self.owner,
                self.report,
                self.save,
                post_stop_observation_s=self.plan.get("post_stop_observation_s", 5.0),
            )
            if limit is not None
            else None
        )
        self.save()

    def save(self):
        path = self.directory / "report.json"
        tmp = path.with_suffix(".tmp")
        tmp.write_text(json.dumps(self.report, indent=2))
        tmp.replace(path)

    def await_ownership(self):
        # ROS service acceptance can precede the matching ROS state publication.
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline:
            state = self.robot.state()
            lease = state["control_lease"]
            if lease["active"] and lease["owner"] == self.owner:
                return
            if lease["active"] or self.cancel.is_set():
                raise AcquisitionFault("ownership replaced during acquisition")
            time.sleep(0.01)
        raise AcquisitionFault("control lease acknowledgement missing from ROS")

    def state(self):
        if self.cancel.is_set() or self.failures:
            raise AcquisitionFault("acquisition interrupted: " + "; ".join(self.failures))
        state = self.robot.state()
        if self._enforce_hold_reference:
            reference = state.get("extra", {}).get("hold_reference", {})
            revision = reference.get("revision", 0)
            if (
                type(revision) is not int
                or revision < 0
                or self.plan.get("hold_reference_revision", 0) != revision
                or (reference.get("active") and revision == 0)
            ):
                raise AcquisitionFault(
                    "hold reference changed or is absent from the execution plan"
                )
        if self.motor_guard is not None and self.motor_guard.active:
            try:
                self.motor_guard.check(state)
            except GuardFault as exc:
                raise AcquisitionFault(str(exc)) from exc
        if (
            not state.get("connected")
            or not state.get("enabled")
            or not state.get("command_ready")
            or state.get("errors")
            or not 0 <= state.get("feedback_age", math.inf) < 0.2
            or state["mode"] in ("freedrive", "fault")
            or state["frames"] != self.plan["frames"]
        ):
            raise AcquisitionFault("invalid feedback, mode or changed controller frames")
        try:
            position = np.asarray(state["tcp_pose"]["position"], dtype=float)
        except (KeyError, TypeError, ValueError) as exc:
            raise AcquisitionFault("invalid measured TCP position") from exc
        if (
            position.shape != (3,)
            or not np.isfinite(position).all()
            or np.any(position < self.plan["workspace_min"])
            or np.any(position > self.plan["workspace_max"])
        ):
            raise AcquisitionFault("measured TCP left the acquisition workspace")
        if self.owned and (
            not state["control_lease"]["active"] or state["control_lease"]["owner"] != self.owner
        ):
            raise AcquisitionFault("calibration control ownership lost")
        if not state["gripper"]["connected"] or state["gripper"]["width"] > 0.006:
            raise AcquisitionFault("unexpected tool state")
        if self.overview is not None:
            try:
                frame = self.overview.read(timeout_s=0.15, max_age_s=0.4)
            except (TimeoutError, RuntimeError) as exc:
                raise AcquisitionFault("external observation is unavailable or stale") from exc
            if frame.received_monotonic - self._overview_recorded_at >= 0.5:
                name = f"frame-{frame.sequence:08}.jpg"
                if not cv2.imwrite(
                    str(self.directory / "overview" / name),
                    frame.image,
                    [cv2.IMWRITE_JPEG_QUALITY, self.plan.get("overview_jpeg_quality", 75)],
                ):
                    raise AcquisitionFault("external observation could not be saved")
                self._overview_recorded_at = frame.received_monotonic
                with (self.directory / "overview" / "frames.jsonl").open("a") as output:
                    output.write(
                        json.dumps(
                            {
                                "image": name,
                                "sequence": frame.sequence,
                                "received_at_unix": frame.received_at_unix,
                                "received_monotonic": frame.received_monotonic,
                                "robot_state_timestamp": state["timestamp"],
                                "robot_mode": state["mode"],
                            }
                        )
                        + "\n"
                    )
        return state

    def move(self, pose, label):
        extended = self.plan.get("extended_settling")
        if extended is not None:
            settings = self.robot.settings()
            values = settings.get("values", {})
            if not isinstance(values, dict):
                raise AcquisitionFault("controller does not match declared extended settling")
            for key in ("goal_settle_time", "goal_timeout"):
                actual = values.get("motion." + key)
                if type(actual) not in (int, float) or actual != extended[key + "_s"]:
                    raise AcquisitionFault("controller does not match declared extended settling")
            self.report["extended_settling_settings"] = settings
            self.save()
        observation_pose = next(
            (
                entry.get("predicted_observation_pose", pose)
                for entry in self.plan["waypoints"]
                if entry["id"] == label and entry["pose"] == pose
            ),
            pose,
        )
        previous = (self.state().get("motion") or {}).get("id")
        goal_wait = self.plan.get("goal_wait_timeout_s", 35.0)
        movement = {
            "id": label,
            "target": pose,
            "request_status": "submitting",
            "goal_wait_timeout_s": goal_wait,
        }
        if observation_pose != pose:
            movement["predicted_observation_pose"] = copy.deepcopy(observation_pose)
        self.report["moves"].append(movement)
        self.save()
        submitted_at = time.monotonic()
        try:
            motion = self.robot.movel(
                pose,
                speed=self.plan["speed_m_s"],
                angular_speed=self.plan["angular_speed_rad_s"],
            )
        except Exception as exc:
            movement.update(
                request_status="not_confirmed",
                request_error=str(exc),
                request_s=time.monotonic() - submitted_at,
            )
            self.save()
            raise
        movement.update(
            command=motion, request_status="accepted", request_s=time.monotonic() - submitted_at
        )
        self.save()
        stable_since, stable_pose = None, None
        deadline = time.monotonic() + motion["duration"] + goal_wait
        while time.monotonic() < deadline:
            state = self.state()
            if (
                self.plan.get("record_motion_feedback")
                and state.get("timestamp") != self._telemetry_timestamp
            ):
                self._telemetry_timestamp = state.get("timestamp")
                self.report["motion_feedback"] = "motion-feedback.jsonl"
                with (self.directory / "motion-feedback.jsonl").open("a") as output:
                    output.write(
                        json.dumps(
                            {
                                "label": label,
                                "received_monotonic": time.monotonic(),
                                "state": state,
                                "scope": "controller feedback at ROS publication rate; not external metrology",
                            }
                        )
                        + "\n"
                    )
            observed_motion = (state.get("motion") or {}).get("id")
            if observed_motion == previous:
                time.sleep(0.02)
                continue
            if observed_motion != motion["id"]:
                raise AcquisitionFault("another motion replaced calibration movement")
            result = self.robot.motion(motion["id"])
            if result["status"] == "succeeded":
                delta, angle = pose_distance(pose, state["tcp_pose"])
                if delta > 0.0015 or angle > 0.01:
                    raise AcquisitionFault("movement ended outside sampling interval")
                movement.update(result=result, measured_pose=state["tcp_pose"])
                print(label, "arrived", round(delta * 1000, 3), "mm", flush=True)
                return result
            if result["status"] not in ("queued", "running"):
                movement.update(result=result, measured_pose=state.get("tcp_pose"))
                self.save()
                raise AcquisitionFault("controller movement ended: " + json.dumps(result))
            delta, angle = pose_distance(pose, state["tcp_pose"])
            # Sampling can deliberately stop a stable, completed geometric path.
            # This does NOT classify the robot as reaching its commanded position.
            envelope = self.plan.get(
                "stable_observation_envelope", {"position_m": 0.0025, "angle_rad": 0.02}
            )
            observation_delta, observation_angle = pose_distance(
                observation_pose, state["tcp_pose"]
            )
            eligible = (
                not self.plan.get("require_goal_success", False)
                and result.get("progress", 0) >= 1
                and observation_delta < envelope["position_m"]
                and observation_angle < envelope["angle_rad"]
                and np.linalg.norm(state["velocities"]) < 0.005
            )
            if eligible:
                if stable_pose is None or any(
                    a > b
                    for a, b in zip(pose_distance(stable_pose, state["tcp_pose"]), (0.00015, 0.001))
                ):
                    stable_since, stable_pose = time.monotonic(), copy.deepcopy(state["tcp_pose"])
                elif time.monotonic() - stable_since >= self.plan.get("sampling_stable_s", 0.7):
                    self.robot.stop()
                    movement.update(
                        result_scope="intentional stable observation stop; not target accuracy success",
                        target_distance_m=delta,
                        target_angle_rad=angle,
                        observation_distance_m=observation_delta,
                        observation_angle_rad=observation_angle,
                        observation_envelope=copy.deepcopy(envelope),
                        measured_pose=state["tcp_pose"],
                    )
                    self.save()
                    print(
                        label, "stable observation stop", round(delta * 1000, 3), "mm", flush=True
                    )
                    return movement
            else:
                stable_since, stable_pose = None, None
            time.sleep(0.025)
        raise AcquisitionFault("calibration movement timeout")

    def capture(self, entry, attempt=0):
        # Allow image pipeline to drain, then check separate observations for motion.
        time.sleep(self.plan.get("settle_s", 0.5))
        first = {
            name: self.toolkit.detect(camera.read(timeout_s=2, max_age_s=0.25).image)
            for name, camera in self.cameras.items()
        }
        before = self.state()
        time.sleep(0.35)
        result = {
            "id": entry["id"],
            "attempt": attempt,
            "requested_pose": entry["pose"],
            "cameras": {},
        }
        for name, camera in self.cameras.items():
            frame = camera.read(timeout_s=2, max_age_s=0.2)
            observation = self.toolkit.detect(frame.image)
            minimum = self.plan.get("minimum_corners", 16)
            if name == "wrist" and observation["count"] < minimum:
                raise ObservationRejected(f"{name} has fewer than {minimum} usable corners")
            usable = observation["count"] >= minimum
            displacement = None
            try:
                if usable:
                    displacement = board_displacement(first[name], observation)
            except AcquisitionFault:
                if name == "wrist":
                    raise
                usable = False
            if displacement is not None and displacement > 2.0:
                raise ObservationRejected(
                    f"{name} image displacement {displacement:.3f} px exceeds 2"
                )
            path = self.directory / (entry["id"] + f"-a{attempt:02}-" + name + ".png")
            if not cv2.imwrite(str(path), frame.image):
                raise OSError("image write failed")
            result["cameras"][name] = {
                "image": path.name,
                "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
                "source": {
                    "image_topic": getattr(camera, "topic", None),
                    "health_topic": getattr(camera, "health_topic", None),
                    "mode": getattr(camera, "mode", None),
                },
                "received_at_unix": frame.received_at_unix,
                "received_monotonic": frame.received_monotonic,
                "connection_id": frame.connection_id,
                "decoder_threads_applied": getattr(camera, "decoder_threads_applied", None),
                "sequence": frame.sequence,
                "observation": observation,
                "stability_median_px": displacement,
                "pose_usable": usable,
                "rejection_reason": None if usable else "occluded/insufficient identified corners",
            }
        after = self.state()
        delta, angle = pose_distance(before["tcp_pose"], after["tcp_pose"])
        if delta > 0.0003 or angle > 0.003:
            raise ObservationRejected("robot moved during paired camera observation")
        result.update(
            before=before,
            after=after,
            tcp_to_base=pose_matrix(after["tcp_pose"]).tolist(),
            pose_scope="measured controller TCP; no assumption of absolute accuracy",
            timestamp_scope="host decode receipt; camera exposure timestamps unavailable",
        )
        (self.directory / (entry["id"] + ".json")).write_text(json.dumps(result, indent=2))
        self.report["samples"].append(result)
        self.save()
        print(
            entry["id"],
            "captured",
            {n: c["observation"]["count"] for n, c in result["cameras"].items()},
            flush=True,
        )

    def observe(self, count):
        """Measure a stationary view without acquiring control or sending commands."""
        if type(count) is not int or not 1 <= count <= 300:
            raise ValueError("observation count must be within 1..300")
        self.report["hardware_commands_sent"] = False
        old_signals = {}
        try:
            for sig in (signal.SIGINT, signal.SIGTERM):
                old_signals[sig] = signal.signal(sig, lambda *_: self.cancel.set())
            initial = self.state()
            self.report["initial"] = initial
            self.report["status"] = "observing"
            for i in range(count):
                state = self.state()
                if state["mode"] != "idle" or state["control_lease"]["active"]:
                    raise AcquisitionFault(
                        "stationary observation interrupted by another controller"
                    )
                if any(
                    a > b
                    for a, b in zip(
                        pose_distance(initial["tcp_pose"], state["tcp_pose"]),
                        (0.0003, 0.003),
                    )
                ):
                    raise AcquisitionFault("robot changed pose during stationary observation")
                self.capture({"id": f"n{i:03}", "pose": initial["tcp_pose"]})
                after = self.report["samples"][-1]["after"]
                if after["mode"] != "idle" or after["control_lease"]["active"]:
                    raise AcquisitionFault(
                        "stationary observation interrupted during image capture"
                    )
            self.report["status"] = "observed"
            self.report["final"] = self.state()
        except BaseException as exc:
            self.report.update(status="observation_stopped", error=str(exc))
            raise
        finally:
            for sig, old in old_signals.items():
                signal.signal(sig, old)
            self.save()

    def run(self):
        self._enforce_hold_reference = True
        state = self.state()
        if state["mode"] != "idle" or state["control_lease"]["active"]:
            raise AcquisitionFault("robot must initially be idle and unleased")
        delta, angle = pose_distance(state["tcp_pose"], self.plan["start"])
        if delta > 0.0015 or angle > 0.01:
            raise AcquisitionFault("robot left recorded start pose")
        for camera in self.cameras.values():
            camera.read(timeout_s=10, max_age_s=0.2)
        old_signals = {}
        for sig in (signal.SIGINT, signal.SIGTERM):
            old_signals[sig] = signal.signal(sig, lambda *_: self.cancel.set())
        done = threading.Event()
        worker = None
        sampling_completed = False
        try:
            self.robot.acquire_control(self.owner, 3)
            self.owned = True
            self.await_ownership()
            self.report["initial"] = self.state()
            self.report["settings"] = self.robot.settings()
            self.report["status"] = "running"
            self.save()

            def renew():
                while not done.wait(0.5):
                    try:
                        self.robot.renew_control(3)
                    except Exception as exc:
                        self.failures.append(type(exc).__name__ + " during lease renewal")
                        return

            worker = threading.Thread(target=renew, daemon=True)
            worker.start()
            if self.motor_guard is not None:
                try:
                    self.motor_guard.arm(self.robot)
                except GuardFault as exc:
                    raise AcquisitionFault(str(exc)) from exc
            for entry in self.plan["waypoints"]:
                self.move(entry["pose"], entry["id"])
                for attempt in range(8):
                    try:
                        self.capture(entry, attempt)
                        break
                    except ObservationRejected as exc:
                        self.report.setdefault("rejected_observations", []).append(
                            {"id": entry["id"], "attempt": attempt, "reason": str(exc)}
                        )
                        self.save()
                        if attempt == 7:
                            raise
                        self.state()
                        time.sleep(0.5)
            sampling_completed = True
            # Guard cleanup persists snapshots using this same report. Keep its
            # durable status nonterminal until observation, restoration and lease
            # release have all returned; abrupt exit must not leave "captured".
            self.report["status"] = "stopping"
            self.save()
        except BaseException as exc:
            self.report.update(status="stopped", error=str(exc))
            raise
        finally:
            # Cleanup uses an independent ROS executor with the same server and lease.
            # If ROS is unavailable, preserve cleanup_failed; the controller lease expiry
            # remains responsible for holding. Never fall back to another transport.
            # Only the original lease owner may stop or release; never recover by moving.
            try:
                with self.robot.fork(timeout=1) as c:
                    state = c.query_state()
                    if (
                        self.owned
                        and state["control_lease"]["active"]
                        and state["control_lease"]["owner"] == self.owner
                    ):
                        c.stop()
                        if self.motor_guard is not None:
                            self.motor_guard.finish(c)
                            if self.motor_guard.stopped_event is not None and not self.report.get(
                                "error"
                            ):
                                self.report.update(
                                    status="stopped",
                                    error="Motor velocity event observed after sampling",
                                    post_stop_failure=copy.deepcopy(self.motor_guard.stopped_event),
                                )
                        self.report["final"] = c.state()
                        done.set()
                        if worker:
                            worker.join(timeout=3)
                        c.release_control()
                        self.owned = False
                    elif self.owned:
                        raise AcquisitionFault(
                            "ownership lost before cleanup; no settings overwrite"
                        )
            except Exception as exc:
                self.report.update(status="cleanup_failed", cleanup_error=str(exc))
            finally:
                done.set()
                if worker:
                    worker.join(timeout=3)
            for sig, old in old_signals.items():
                signal.signal(sig, old)
            if (
                sampling_completed
                and not self.report.get("cleanup_error")
                and not self.report.get("error")
            ):
                if self.cancel.is_set() or self.failures:
                    self.report.update(
                        status="stopped",
                        error="acquisition interrupted during cleanup: " + "; ".join(self.failures),
                    )
                else:
                    self.report["status"] = "captured"
            self.save()
            if self.report.get("cleanup_error") and not self.report.get("error"):
                raise AcquisitionFault(self.report["cleanup_error"])
            if self.report.get("post_stop_failure") or (
                sampling_completed and self.report.get("error")
            ):
                raise AcquisitionFault(self.report["error"])


def main():
    # One explicit hardware entry owns capability checks and source adapters.
    from .current_capture import main as capture_main

    capture_main()


if __name__ == "__main__":
    main()
