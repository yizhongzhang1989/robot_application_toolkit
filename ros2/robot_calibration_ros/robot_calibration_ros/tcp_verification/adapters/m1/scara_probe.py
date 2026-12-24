"""One-shot, fixed-yaw M1 probing with independent visual contact and stop evidence."""

import hashlib
import json
import math
import os
import signal
import threading
import time
from pathlib import Path

import cv2
import numpy as np
from dobot_control import line_path, linear, model, point, wide
from dobot_control.hardware import FREEZE_LIMIT, STALE
from robot_application_toolkit.console_control import fresh_state
from robot_calibration.capture import atomic_json
from robot_calibration.experiments.contact import spring_observation
from robot_calibration.experiments.contact_evidence import qualify_contact
from robot_runtime_common.tcp_catalog import digest

from robot_calibration_ros.point_capture import identity, require_idle

from .scara_board import (
    APPROACH_M,
    MAX_OVERTRAVEL_M,
    PROBE_STEP_M,
    route,
    tip_position,
)
from .scara_contact_evidence import ContactTrace, frame_digest, frame_name
from .scara_evidence import (
    check_ratios,
    observed_line,
    path_limit_issues,
    path_receipt,
    preview_path,
    reviewed_target,
    round_count,
    verified_rates,
    waypoint,
)


def validate_visit_steps(start, steps):
    """Use the installed controller planner with exact optional per-leg AccL."""
    if any("cp" in step for step in steps):
        from dobot_control import curved

        from .curve_request import segments_for

        frozen_start = model.checked(steps[0]["path_start_positions"])
        if not model.near(start, frozen_start, model.REST_RANGE):
            raise ValueError("机器人位置已离开冻结的曲线起点")
        curved.plan(frozen_start, segments_for(steps), wide.MODEL_WORKSPACE)
        return
    previous = start
    for number, step in enumerate(steps, 1):
        try:
            line_path.leg(
                previous,
                step["positions"],
                step["speed"],
                wide.MODEL_WORKSPACE,
                acc_l=step.get("acceleration"),
            )
        except ValueError as exc:
            raise ValueError(f"控制器驱动拒绝第 {number} 段：{exc}") from exc
        previous = step["positions"]


def preview_visit_path(client, state, steps, limits=None, expected_ratios=None):
    """Ask the bound controller to review the exact request, without starting motion."""
    if any("cp" in step for step in steps):
        from .curve_request import preview

        return preview(client, state, steps, limits, expected_ratios)
    lines = []
    for step in steps:
        speed = step["speed"]
        if type(speed) is not int or not 1 <= speed <= 100:
            raise ValueError("仅到位路径需要逐段指定 1–100% 的整数 SpeedL")
        lines.append(dict(positions=step["positions"], speed=speed))
        if "acceleration" in step:
            acceleration = step["acceleration"]
            if type(acceleration) is not int or not 1 <= acceleration <= 100:
                raise ValueError("仅到位路径需要逐段指定 1–100% 的整数 AccL")
            if (limits or {}).get("acc_l_selectable") is not True:
                raise ValueError("控制器未声明支持逐段 AccL，请更新控制器")
            lines[-1]["acceleration"] = acceleration
    requested = digest(lines)
    reviewed = client.preview_lines(lines)
    if (
        not reviewed.get("plan_id")
        or reviewed.get("identity") != list(point.identity(state))
        or reviewed.get("motion_authorized") is not False
        or reviewed.get("interpolation") != "MovL"
        or digest(reviewed.get("lines")) != requested
        or not model.near(reviewed["start"], state["positions"], model.REST_RANGE)
        or reviewed.get("rate_profile") != (limits or {}).get("profile_id")
    ):
        raise RuntimeError("控制器预检与请求的路线、倍率、起点或控制器身份不符")
    validate_visit_steps(reviewed["start"], steps)
    ratios = reviewed.get("planned_ratios")
    if (limits or {}).get("protocol") == "positions_speed_v1":
        previous = reviewed["start"]
        expected = []
        for step in steps:
            move = line_path.leg(
                previous,
                step["positions"],
                step["speed"],
                wide.MODEL_WORKSPACE,
                acc_l=step.get("acceleration"),
            )
            expected.append(dict(speed_l=move.speed, acc_l=move.acceleration, cp=0))
            previous = step["positions"]
        if ratios != expected:
            raise RuntimeError("控制器计划倍率与逐段请求不符")
    elif limits is not None:
        check_ratios(steps, limits, ratios, start=reviewed["start"])
    if ratios is not None and (
        not isinstance(ratios, list)
        or len(ratios) != len(steps)
        or any(
            not isinstance(r, dict)
            or type(r.get("speed_l")) is not int
            or r["speed_l"] != s["speed"]
            or ("acc_l" in r and (type(r["acc_l"]) is not int or not 1 <= r["acc_l"] <= 100))
            or ("acceleration" in s and r.get("acc_l") != s["acceleration"])
            for r, s in zip(ratios, steps, strict=True)
        )
    ):
        raise RuntimeError("控制器计划倍率与逐段请求不符")
    if expected_ratios is not None and ratios != expected_ratios:
        raise RuntimeError("控制器更改了已核对的逐段倍率")
    return reviewed


def monitor_feedback(s, now, freeze_faults):
    """Check live packet delivery separately from the age of a distinct M1 sample."""
    transport_age = now - s["timestamp"]
    clock = s["feedback_clock"]
    if (
        s["backend"] != "hardware"
        or s["connected"] is not True
        or s["errors"]
        or s["mode"] == "fault"
        or not 0 <= transport_age < 0.2
        or not 0 <= s["feedback_age"] < math.inf
        or clock["freeze_faults"] != freeze_faults
    ):
        raise RuntimeError("Stale, faulted or disconnected M1 feedback")
    if not s["feedback_frozen"]:
        if s["feedback_age"] >= 0.2:
            raise RuntimeError("Stale measurement without live duplicate packets")
        return
    # Only the native receiver can identify byte-for-byte repeats. This
    # observation is never used for an endpoint, handoff or settling proof.
    if (
        s["feedback_backend"] != "cpp"
        or not 0 <= s["feedback_packet_age"] < STALE - transport_age
        or not 0 < clock["freeze_ms"] <= 1000 * FREEZE_LIMIT
        or not 0 <= s["feedback_age"] - clock["freeze_ms"] / 1000 < 0.2
    ):
        raise RuntimeError("M1 packet delivery lost or device clock frozen")


def review(plan, expected, current, board):
    if (
        not expected
        or digest(plan) != expected
        or not 0 <= time.time() - plan["created_unix"] <= 600
    ):
        raise ValueError("Review hash is missing, changed or older than 10 minutes")
    position_only = current["position_only"]
    if type(position_only) is not bool or bool(current["contact_profile"]) == position_only:
        raise ValueError("Inconsistent observation mode or contact profile")
    if current.get("line_acceleration") != plan.get("line_acceleration"):
        raise ValueError("Line acceleration changed after review")
    if current.get("line_speed") != plan.get("line_speed"):
        raise ValueError("Line speed changed after review")
    if round_count(plan) != round_count(current):
        raise ValueError("Contact rounds changed after review")
    if plan.get("require_50_30", False) != current.get("require_50_30", False):
        raise ValueError("Required linear rates changed after review")
    for key in (
        "target_rates",
        "linear_path_rates",
        "linear_path_rate_envelope",
        "linear_path_limits",
        "planned_ratios",
    ):
        if plan.get(key) != current.get(key):
            raise ValueError("Controller path settings changed after review: " + key)
    if plan["blockers"] or current["blockers"]:
        raise ValueError("Resolve every preflight issue and regenerate the plan")
    for key in (
        "schema_version",
        "position_only",
        "activation",
        "mode",
        "station_id",
        "devices",
        "controller",
        "server",
        "robot_id",
        "overview_device",
        "ros_domain",
        "camera_id",
        "wrist_id",
        "tool_id",
        "controller_identity",
        "generation",
        "calibration",
        "tool",
        "contact_profile",
    ):
        if current[key] != plan[key]:
            raise ValueError("Installation changed: " + key)
    if not model.near(plan["start"], current["start"], model.REST_RANGE):
        raise ValueError("Robot moved after review")
    reference = plan["board"]
    if reference.get("path_mode", "straight") != current["board"].get("path_mode", "straight"):
        raise ValueError("Path mode changed after review")
    if reference.get("point_distance_mm", 0.0) != current["board"].get("point_distance_mm", 0.0):
        raise ValueError("Feature point distance changed after review")
    board.check_reviewed(reference, current["board"])
    if (
        route(
            reference,
            plan["start"],
            plan["tool"]["definition"]["position"],
            position_only=position_only,
            line_speed=plan.get("line_speed"),
            line_acceleration=plan.get("line_acceleration"),
        )
        != plan["steps"]
    ):
        raise ValueError("Route differs from reviewed geometry")


class Spring:
    """Qualify a signed contact response on this actual nozzle, without moving it."""

    @staticmethod
    def validate_settings(spec):
        for key in ("safe_travel_mm", "measured_compression_mm"):
            value = spec.get(key)
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError(f"Missing physical nozzle measurement: {key}")
        if spec["safe_travel_mm"] < 2 or not 0.15 <= spec["measured_compression_mm"] <= 1:
            raise ValueError("Check the measured probe travel and reference compression")
        direction = spec.get("direction")
        if direction is not None and (type(direction) is not int or direction not in (-1, 1)):
            raise ValueError("Expected compression direction -1, 1 or null for measured direction")
        for key in ("moving_roi", "fixed_roi"):
            roi = spec.get(key)
            if not isinstance(roi, list) or len(roi) != 4 or not all(type(x) is int for x in roi):
                raise ValueError(f"Expected four image coordinates: {key}")

    def __init__(self, folder, entry, device):
        folder = Path(folder)
        spec = json.loads((folder / "profile.json").read_text())
        self.validate_settings(spec)
        if (
            spec["tool_digest"] != digest(entry)
            or spec["camera_id"] != device["id"]
            or spec["topic"] != device["topics"]["image"]["name"]
        ):
            raise ValueError("Check the probe, optical source and measured compliance")
        self.config = dict(
            moving_roi=spec["moving_roi"],
            fixed_roi=spec["fixed_roi"],
            # Unsigned tracking is only used on the mechanically loaded fixture.
            # The live observer below always has a measured sign.
            compression_direction=0,
            trigger_px=1.5,
            ceiling_px=10.0,
        )
        hashes = {}

        def read(name):
            path = folder / name
            raw = path.read_bytes()
            hashes[name] = hashlib.sha256(raw).hexdigest()
            im = cv2.imdecode(np.frombuffer(raw, dtype=np.uint8), cv2.IMREAD_COLOR)
            if im is None or list(im.shape[1::-1]) != spec["image_size"]:
                raise ValueError("Spring image resolution mismatch")
            return im

        self.reference = read("free-0.png")
        for roi in (spec["moving_roi"], spec["fixed_roi"]):
            left, top, right, bottom = roi
            if not (
                6 <= left < right <= self.reference.shape[1] - 6
                and 20 <= top < bottom <= self.reference.shape[0] - 20
            ):
                raise ValueError("Spring ROI lacks search margin")

        def captures(phase):
            return [
                self.measure(read(f"{phase}-{i}.png"))["relative_translation_px"][1]
                for i in range(3)
            ]

        free = captures("free")
        pressed = captures("pressed")
        returned = captures("released")
        direction = 1 if np.median(pressed) > 0 else -1
        pressed = [v * direction for v in pressed]
        if (
            max(map(abs, free + returned)) > 0.75
            or min(pressed) < 2
            or np.ptp(pressed) > 1
            or spec.get("direction") not in (None, direction)
            or len(set(hashes.values())) < 3
        ):
            raise ValueError("No repeatable signed compression and free return")
        self.config["compression_direction"] = direction
        self.px_per_mm = float(np.median(pressed) / spec["measured_compression_mm"])
        if not 5 <= self.px_per_mm <= 20:
            raise ValueError("Unexpected spring travel scale")
        self.config["ceiling_px"] = min(10.0, self.px_per_mm * min(1.0, spec["safe_travel_mm"] / 2))
        self.signature = digest(dict(spec=spec, hashes=hashes, direction=direction))
        self.folder, self.files = folder, list(hashes)

    @classmethod
    def saved(cls, folder, plan):
        camera = plan["wrist_id"]
        device = dict(id=camera, topics=plan["devices"][camera]["topics"])
        spring = cls(folder / "spring-reference", plan["tool"], device)
        if spring.signature != plan["contact_profile"]:
            raise ValueError("Archived spring reference differs from the reviewed tool or camera")
        return spring

    def archive(self, folder, plan):
        reference = folder / "spring-reference"
        reference.mkdir()
        for name in ["profile.json", *self.files]:
            (reference / name).write_bytes((self.folder / name).read_bytes())
        return self.saved(folder, plan)

    def measure(self, image):
        if image.shape != self.reference.shape:
            raise ValueError("Wrist image size changed")
        return spring_observation(self.reference, image, self.config)


class Run:
    def __init__(self, plan, client, top, wrist, usb, spring, board, folder, bound):
        self.plan, self.client, self.top, self.wrist, self.usb = plan, client, top, wrist, usb
        self.spring, self.board, self.folder, self.bound = spring, board, folder, bound
        self.tool = plan["tool"]["definition"]["position"]
        self.position_only = plan["position_only"]
        self.rounds = round_count(plan)
        self.round_number = 1
        self.strict_rates = plan.get("require_50_30", False)
        self.target = reviewed_target(plan) if self.strict_rates else None
        if self.strict_rates and self.rounds != 5:
            raise ValueError("Strict rate verification requires exactly five rounds")
        if self.strict_rates and self.position_only:
            if (
                plan.get("linear_path_rates") is not True
                or plan.get("linear_path_rate_envelope") is not True
            ):
                raise ValueError("Controller did not declare path rates and rate envelope")
            limits = plan.get("linear_path_limits")
            issues = path_limit_issues(limits, self.target, loopback=plan["mode"] == "loopback")
            if issues:
                raise ValueError("; ".join(issues))
            check_ratios(plan["steps"], limits, plan.get("planned_ratios"), start=plan["start"])
        if not self.strict_rates and self.position_only:
            validate_visit_steps(plan["start"], plan["steps"])
        self.motion_ids = set()
        self.last_waypoint_ms = -1
        if type(self.position_only) is not bool or self.position_only != (spring is None):
            raise ValueError("Observation mode differs from probe configuration")
        self.generation = plan["generation"]
        self.q = plan["start"]
        self.line = None
        self.fault = None
        self.freeze_faults = None
        self.started = False
        self.stop_lock = threading.Lock()
        self.observer_lock = threading.Lock()
        self.stopped = threading.Event()
        self.abort = threading.Event()
        self.trigger_seen = threading.Event()
        self.overview = None
        self.wrist_frame = None
        self.wrist_sequence = 0
        self.last_motion_id = None
        self.point_events = []
        self.trigger_images = []
        self.trace = ContactTrace(folder, plan, spring) if not self.position_only else None
        self.top_sequence = 0
        self.phase = "preflight"
        self.index = None
        self.rows = []
        self.report = dict(
            status="preflight",
            plan_sha256=digest(plan),
            mode=plan["mode"],
            position_only=self.position_only,
            point_distance_mm=plan["board"].get("point_distance_mm", 0.0),
            start=plan["start"],
            completed=self.rows,
            physical_corner_centering_verified=False,
            controller_frame_installed=False,
        )
        self.report.update(
            requested_rounds=self.rounds,
            target_rates=self.target,
            completed_rounds=0,
            points_per_round=len(plan["board"]["targets"]),
            contact_verified=False,
            position_verified=False,
            acceptance_50_30=False,
            position_acceptance_50_30=False,
            measured_legs=0,
            verified_50_30_legs=0,
            rounds=[],
        )

    def persist(self):
        atomic_json(self.folder / "result.json", self.report)

    def event(self, kind, **data):
        data["round"] = self.round_number
        row = dict(time_unix=time.time(), kind=kind, index=self.index, phase=self.phase, **data)
        if not self.position_only and self.index is not None:
            self.point_events.append(row)
        with (self.folder / "events.jsonl").open("a") as stream:
            stream.write(json.dumps(row, allow_nan=False, ensure_ascii=False) + "\n")
            stream.flush()
            os.fsync(stream.fileno())

    def guard(self):
        if self.abort.is_set() or self.fault:
            raise RuntimeError(self.fault or "Operator stop")
        if not self.bound():
            raise RuntimeError("ROS source disappeared or was replaced")

    def state(self, *, released=False):
        self.guard()
        s = self.client.query_state()
        if (
            identity(s) != self.plan["controller_identity"]
            or s["command_generation"] != self.generation
        ):
            raise RuntimeError("Changed controller, command, connection, tool or physical takeover")
        require_idle(s, released=released)
        if not model.near(s["positions"], self.q):
            raise RuntimeError("Endpoint or measured start differs from the plan")
        return s

    def stop(self):
        with self.stop_lock:
            if not self.started:
                return
            self.started = False
            with self.observer_lock:
                self.stopped.set()
            self.report["stop_confirmed"] = False
            try:
                with self.client.scoped() as c:
                    c.server_instance = self.plan["server"]
                    try:
                        s = c.state()
                    except RuntimeError:
                        s = c.query_state()
                    if identity(s)[:3] != self.plan["controller_identity"][:3]:
                        raise RuntimeError("Physical authority changed: confirm stop locally")
                    if s.get("stop_unconfirmed") or s.get("recovery_required"):
                        raise RuntimeError("Manual stop recovery required")
                    stopped = c.stop()
                    require_idle(stopped, released=True)
                    final = c.query_state()
                    require_idle(final, released=True)
                    if (
                        identity(final) != self.plan["controller_identity"]
                        or final["command_ready"]
                    ):
                        raise RuntimeError("Released controller not confirmed")
                    self.report.update(
                        stop_confirmed=True,
                        final=final["positions"],
                        final_tcp_m=tip_position(final["positions"], self.tool),
                        final_generation=final["command_generation"],
                    )
            except Exception as exc:
                self.report["stop_error"] = str(exc)
                self.abort.set()

    def monitor_spring(self, amount):
        phase = self.phase
        if amount < self.spring.config["trigger_px"]:
            return
        if phase == "probe":
            # A transient between endpoint samples must also inhibit the next step.
            self.trigger_seen.set()
        elif phase not in ("held", "lift"):
            raise RuntimeError("Unexpected contact outside probing")

    def monitor_state(self):
        return self.client.state()

    def observation_failed(self, source, exc):
        # A pending read may finish after stop has retired the observers.
        # Serialize that boundary and retain the first failure, including its
        # timing, instead of replacing it with a secondary USB timeout.
        with self.observer_lock:
            if self.stopped.is_set():
                return False
            if not self.fault:
                self.fault = str(exc)
                frame = self.overview
                self.report["observation_failure"] = dict(
                    source=source,
                    error=self.fault,
                    time_unix=time.time(),
                    phase=self.phase,
                    index=self.index,
                    motion_completed=self.report.get("motion_completed", False),
                    overview_sequence=frame.sequence if frame is not None else None,
                    overview_age_s=time.monotonic() - frame.received_monotonic
                    if frame is not None
                    else None,
                )
            self.abort.set()
            return True

    def watch(self):
        # Independent of a pending acknowledgement or a blocked camera consumer.
        while not self.stopped.wait(0.025):
            try:
                self.guard()
                if not self.started or self.stop_lock.locked():
                    continue
                s = self.monitor_state()
                monitor_feedback(s, time.time(), self.freeze_faults)
                if s.get("feedback_frozen"):
                    if not self.position_only:
                        raise RuntimeError("A contact probe requires advancing measurements")
                    self.report["repeated_feedback_observed"] = True
                    self.report["max_repeat_ms"] = max(
                        self.report.get("max_repeat_ms", 0), s["feedback_clock"]["freeze_ms"]
                    )
                if (
                    identity(s) != self.plan["controller_identity"]
                    or not s["enabled"]
                    or s.get("drag")
                    or s.get("jog")
                    or s.get("stop_unconfirmed")
                    or s.get("recovery_required")
                    or not s["ros2_control"]["armed"]
                    or s["ros2_control"]["stopping"]
                ):
                    raise RuntimeError(
                        f"Motion interlock lost: mode={s['mode']}, "
                        f"enabled={s['enabled']}, takeover={s['takeover_generation']}, "
                        f"armed={s['ros2_control']['armed']}, stopping={s['ros2_control']['stopping']}"
                    )
                line = self.line
                if line is not None:
                    line.check(s["positions"])
                if (
                    self.overview is None
                    or not 0 <= time.monotonic() - self.overview.received_monotonic < 0.4
                ):
                    raise RuntimeError("Lost USB overview")
                self.top.read(timeout_s=0.05, max_age_s=0.4)
                frame = self.wrist.read(timeout_s=0.05, max_age_s=0.4)
                self.wrist_frame = frame
                if not self.position_only:
                    self.monitor_spring(self.spring.measure(frame.image)["compression_px"])
            except Exception as exc:
                if self.observation_failed("monitor", exc):
                    self.stop()
                return

    def observe_usb(self):
        seq = 0
        while not self.stopped.is_set():
            try:
                frame = self.usb.read(after_sequence=seq, timeout_s=0.4, max_age_s=0.35)
                with self.observer_lock:
                    if self.stopped.is_set():
                        return
                    self.overview = frame
                seq = frame.sequence
            except Exception as exc:
                self.observation_failed("usb", RuntimeError(f"USB: {exc}"))
                return

    def settled(self):
        start = None
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            s = self.state()
            if not model.near(model.vector(s["velocities"]), [0] * 4, (0.04, 0.04, 0.005, 0.2)):
                start = None
            elif start is None or not model.near(s["positions"], start[1], model.REST_RANGE):
                start = (s["timestamp_ms"], s["positions"], time.monotonic())
            elif s["timestamp_ms"] - start[0] >= 150 and time.monotonic() - start[2] >= 0.15:
                return s
            self.abort.wait(0.035)
        raise RuntimeError("No continuous stationary endpoint")

    def begin(self):
        # This service is shared: a ready driver is usable by every ROS client.
        # Only an unarmed controller needs the explicit attach/enable handshake.
        # Never rearm automatically between points after an interruption.
        with self.stop_lock:
            self.guard()
            state = self.state(released=None)
            self.freeze_faults = state["feedback_clock"]["freeze_faults"]
            self.started = True
            reused = state["ros2_control"]["armed"]
            if reused:
                result = state
            else:
                result = self.client.enable()
                self.generation += 1
            if (
                identity(result) != self.plan["controller_identity"]
                or result["command_generation"] != self.generation
            ):
                raise RuntimeError("Enable identity changed")
            require_idle(result, released=False)
            self.report["control_start"] = dict(reused=reused, generation=self.generation)
            deadline = time.monotonic() + 1
            while time.monotonic() < deadline:
                self.guard()
                try:
                    state = fresh_state(self.client, "hardware")
                except RuntimeError:
                    self.abort.wait(0.025)
                    continue
                if state["command_generation"] == self.generation:
                    require_idle(state, released=False)
                    return
                self.abort.wait(0.025)
        raise RuntimeError("Controller enable was not confirmed on the ROS topic")

    def move_step(self, step, phase=None, goal=None):
        options = {"acceleration": step["acceleration"]} if "acceleration" in step else {}
        return self.move(
            step["positions"] if goal is None else goal,
            step["speed"],
            phase or step["phase"],
            **options,
        )

    def move(self, q, speed, phase, *, acceleration=None):
        self.phase = phase
        state = self.state()
        if model.near(state["positions"], q):
            if phase not in {"traverse", "return"}:
                raise RuntimeError("Unresolved vertical step within arrival tolerance")
            self.q = q
            return
        checked = linear.plan(state["positions"], q, wide.MODEL_WORKSPACE)
        if self.strict_rates:
            target = point.plan(state["positions"], q, wide.MODEL_WORKSPACE, speed, straight=True)
            if (
                target.speed != speed
                or speed < self.target["speed_l"]
                or target.acceleration < self.target["acc_l"]
            ):
                raise RuntimeError("Controller plan below required SpeedL/AccL")
        pose = model.fk(q)
        options = {"acc_l": acceleration} if acceleration is not None else {}
        preview = self.client.preview_point(pose=pose, frame="base", speed_j=speed, **options)
        if (
            preview["interpolation"] != "MovL"
            or preview["speed_j"] != speed
            or (acceleration is not None and preview.get("acc_l") != acceleration)
            or list(point.identity(state)) != preview["identity"]
            or not model.near(preview["positions"], q, model.HOLD_NOISE)
            or not model.near(preview["start"], self.q)
            or not preview["path"]
        ):
            raise RuntimeError("Controller rejected reviewed straight-line geometry")
        self.line = checked
        self.event("submitting", target=q, speed=speed, **options)
        self.guard()
        if phase == "probe" and self.trigger_seen.is_set():
            raise RuntimeError("Transient contact before submission; no additional descent")
        receipt = self.client.submit_point(preview)
        self.event("admission", receipt=receipt)
        if receipt["status"] != "accepted":
            raise RuntimeError(
                f"Movement not confirmed; no retry: {receipt['status']} {receipt['error']}"
            )
        terminal = self.client.wait_result(
            receipt, timeout=point.timeout(state["positions"], q, speed, straight=True) + 4
        )
        self.event("terminal", result=terminal)
        self.guard()
        task = terminal.get("motion") or {}
        if (
            terminal["status"] != "succeeded"
            or terminal["motion_id"] != receipt["motion_id"]
            or task.get("id") != receipt["motion_id"]
            or task.get("firmware_status") != "succeeded"
            or task.get("interpolation") != "MovL"
            or not model.near(task["positions"], q)
        ):
            raise RuntimeError(
                f"Unsuccessful motion: {terminal['status']} {terminal.get('error', '')}"
            )
        self.generation += 2
        self.report["measured_legs"] += 1
        if verified_rates(task, speed, self.target):
            self.report["verified_50_30_legs"] += 1
        elif self.strict_rates:
            raise RuntimeError("Missing SpeedL/AccL confirmation on the completed MovL")
        self.q = q
        self.line = None
        actual = self.settled()
        if actual["last_motion"]["id"] != receipt["motion_id"]:
            raise RuntimeError("Another command displaced the reviewed motion")
        self.last_motion_id = receipt["motion_id"]
        self.event(
            "settled",
            motion_id=self.last_motion_id,
            timestamp_ms=actual["timestamp_ms"],
            measured=actual["positions"],
            tcp_m=tip_position(actual["positions"], self.tool),
        )

    def check_board(self, label):
        self.guard()
        # Skip the image already buffered when the endpoint was reached.
        self.top_sequence = self.top.read(timeout_s=0.5, max_age_s=0.4).sequence
        frame = self.top.read(after_sequence=self.top_sequence, timeout_s=1, max_age_s=0.35)
        reference = self.plan["board"]["reference"]
        try:
            acquired = self.board.observe(frame.image)
            compare = self.board.check_visible if self.position_only else self.board.check
            error = compare(reference, acquired)
        except ValueError:
            cv2.imwrite(str(self.folder / f"board-rejected-{frame.sequence}.png"), frame.image)
            raise
        if time.monotonic() - frame.received_monotonic > 0.5:
            raise RuntimeError("Board observation expired")
        self.top_sequence = frame.sequence
        self.event(
            "board",
            sequence=frame.sequence,
            max_shift_m=error,
            visible_count=len(acquired["observation"]["corner_indices"]),
            observed=self.index in acquired["observation"]["corner_indices"],
            label=label,
            pose=acquired["board_to_base"],
            rms=acquired["pose"]["reprojection_rms_px"],
        )
        self.guard()

    def witness(self, label, count=3):
        rows = []
        if label == "probe":
            self.trigger_images.clear()
        next_seq = self.wrist.read(timeout_s=0.5, max_age_s=0.4).sequence
        for _ in range(count):
            self.guard()
            frame = self.wrist.read(after_sequence=next_seq, timeout_s=1, max_age_s=0.35)
            if frame.sequence <= self.wrist_sequence:
                raise RuntimeError("Wrist stream did not advance")
            self.wrist_sequence = next_seq = frame.sequence
            spring = self.spring.measure(frame.image)
            row = dict(
                sequence=next_seq,
                time_unix=frame.received_at_unix,
                connection_id=frame.connection_id,
                spring=spring,
            )
            if label != "probe" or spring["compression_px"] >= self.spring.config["trigger_px"]:
                name = frame_name(self.round_number, self.index, label, next_seq)
                row.update(image=name, pixels_sha256=frame_digest(frame.image))
                if label == "probe":
                    self.trigger_images.append((name, frame.image))
                elif not cv2.imwrite(str(self.folder / name), frame.image):
                    raise OSError("Could not store wrist evidence")
            rows.append(row)
        self.event("witness", label=label, samples=rows, motion_id=self.last_motion_id)
        return rows

    def free(self, label):
        rows = self.witness(label)
        if any(abs(row["spring"]["compression_px"]) > 1 for row in rows):
            raise RuntimeError("Nozzle is not at the verified free position")
        return rows

    def visit(self, traverse, approach, limit, lift):
        self.point_events.clear()
        self.index = traverse["index"]
        self.check_board("before_transfer")
        self.move_step(traverse)
        self.check_board("above")
        self.free("free")
        self.move_step(approach)
        self.free("approach")
        self.trigger_seen.clear()
        goal = limit["positions"]
        count = round((APPROACH_M + MAX_OVERTRAVEL_M) / PROBE_STEP_M)
        # Each independent controller target is at most one step below the
        # preceding target. No queued descent can survive a lost observer.
        for k in range(1, count + 1):
            self.check_board("before_probe" if k == 1 else "during_probe")
            if self.trigger_seen.is_set():
                raise RuntimeError("Transient contact between steps; no additional descent")
            q = goal.copy()
            q[2] = goal[2] + (count - k) * PROBE_STEP_M
            self.move_step(limit, "probe", q)
            evidence = self.witness("probe", 2)
            amounts = [r["spring"]["compression_px"] for r in evidence]
            threshold = self.spring.config["trigger_px"]
            if self.trigger_seen.is_set() or max(amounts) >= threshold:
                if min(amounts) < threshold:
                    raise RuntimeError("Inconsistent contact evidence; no additional descent")
                break
        else:
            raise RuntimeError("No spring response within the bounded stroke")
        self.phase = "held"
        held = self.witness("held")
        if any(r["spring"]["compression_px"] < threshold for r in held):
            raise RuntimeError("Contact not sustained")
        measured = self.state()
        self.check_board("held")
        overview = f"round-{self.round_number}-{self.index}-overview.jpg"
        if not cv2.imwrite(str(self.folder / overview), self.overview.image):
            raise OSError("Could not store USB evidence")
        self.move_step(lift)
        returned = self.free("returned")
        self.check_board("after_lift")
        outcome = dict(held=held, returned=returned, visual_stop=min(amounts) >= threshold)
        result = qualify_contact(outcome, self.spring.config)
        if not result["qualified"]:
            raise RuntimeError(str(result["reasons"]))
        actual = self.state()
        for name, image in self.trigger_images:
            if not cv2.imwrite(str(self.folder / name), image):
                raise OSError("Could not store trigger evidence")
        self.trigger_images.clear()
        row = dict(
            index=self.index,
            round=self.round_number,
            overview=overview,
            nominal_m=self.plan["board"]["reference"]["xyz"][self.index],
            flange_at_trigger=measured["positions"],
            flange_after_lift=actual["positions"],
            uncompressed_tcp_m=tip_position(measured["positions"], self.tool),
            returned_tcp_m=tip_position(actual["positions"], self.tool),
            contact=result,
        )
        row["evidence"] = self.trace.point(self.point_events, row, lift)
        self.rows.append(row)
        self.persist()
        print(
            f"Round {self.round_number}/{self.rounds}, corner {self.index}: contact and release "
            f"confirmed ({len(self.rows)}/{self.rounds * self.report['points_per_round']})",
            flush=True,
        )

    def run_rounds(self):
        steps = self.plan["steps"]
        phase = "position" if self.position_only else "probe_limit"
        order = [step["index"] for step in steps if step["phase"] == phase]
        if not order or sorted(order) != sorted(t["index"] for t in self.plan["board"]["targets"]):
            raise RuntimeError("Route does not cover the reviewed corner set")
        for number in range(1, self.rounds + 1):
            self.round_number = number
            self.guard()
            first = len(self.rows)
            self.event("round_start")
            if self.position_only:
                home = self.follow()
                if number < self.rounds:
                    self.check_board("between_rounds")
            else:
                for i in range(0, len(steps) - 1, 4):
                    self.visit(*steps[i : i + 4])
                self.index = None
                self.move_step(steps[-1])
                self.free("end")
                self.check_board("returned")
                home = self.settled()
            self.guard()
            rows = self.rows[first:]
            if (
                [row["index"] for row in rows] != order
                or any(row["round"] != number for row in rows)
                or (
                    not self.position_only
                    and any(row["contact"]["qualified"] is not True for row in rows)
                )
                or not model.near(home["positions"], self.plan["start"])
                or (
                    self.report["rounds"]
                    and home["timestamp_ms"] <= self.report["rounds"][-1]["timestamp_ms"]
                )
            ):
                raise RuntimeError("Incomplete round or unconfirmed return")
            summary = dict(
                number=number,
                points=len(rows),
                returned=home["positions"],
                timestamp_ms=home["timestamp_ms"],
                generation=self.generation,
            )
            if self.position_only:
                summary["motion_id"] = self.report["motion_id"]
            self.event("round_complete", summary=summary)
            self.report["rounds"].append(summary)
            self.report["completed_rounds"] = number
            self.persist()
            label = "positions" if self.position_only else "contacts"
            print(
                f"Round {number}/{self.rounds}: all {len(rows)} {label} and return confirmed",
                flush=True,
            )

    def follow(self):
        """Hand over the sealed route once. No mid-run perception or point dwell."""
        steps = self.plan["steps"]
        rounded = self.plan["board"].get("path_mode", "straight") == "rounded"
        s = self.state()
        preflight = preview_path if self.strict_rates else preview_visit_path
        review = preflight(
            self.client,
            s,
            steps,
            self.plan.get("linear_path_limits"),
            self.plan.get("planned_ratios"),
        )
        self.state()
        lines = review["lines"]
        self.phase = "path"
        ratios = review.get("planned_ratios")
        self.event(
            "path_review",
            count=len(lines),
            digest=digest(lines),
            planned_ratios=ratios,
            rate_profile=review.get("rate_profile"),
            path_start=review["start"],
            target_rates=self.target,
            start_timestamp_ms=s["timestamp_ms"],
        )
        self.guard()
        receipt = (self.client.submit_curves if rounded else self.client.submit_lines)(review)
        self.event("admission", receipt=receipt)
        mid = path_receipt(
            receipt,
            self.plan["server"],
            self.motion_ids,
            kind="curve_path" if rounded else "line_path",
        )
        self.motion_ids.add(mid)
        self.report["motion_id"] = mid
        self.report["segments"] = len(steps)
        cursor, pending = 0, None
        previous_ms = max(self.last_waypoint_ms, s["timestamp_ms"])
        while True:
            self.guard()
            reply = (self.client.pulse_curves if rounded else self.client.pulse_lines)(mid, cursor)
            if reply["id"] != mid or reply["status"] not in ("running", "succeeded"):
                raise RuntimeError(f"Path stopped: {reply.get('error')}")
            for sample in reply["completed"]:
                if cursor >= len(steps):
                    raise RuntimeError("Unexpected extra path waypoint")
                step = steps[cursor]
                self.index, self.phase = step["index"], step["phase"]
                if rounded:
                    from .curve_request import waypoint as curve_waypoint

                    actual = curve_waypoint(sample, step, self.tool, previous_ms)
                else:
                    actual = waypoint(sample, step, self.tool, previous_ms)
                self.event(
                    "waypoint",
                    motion_id=mid,
                    number=cursor + 1,
                    sample=sample,
                    measured_tcp_m=actual,
                )
                self.report["measured_legs"] += 1
                if self.strict_rates:
                    if not observed_line(
                        sample,
                        ratios[cursor],
                        self.plan["controller_identity"],
                        mid,
                        cursor + 1,
                        previous_ms,
                    ):
                        raise RuntimeError(
                            f"Missing or mismatched SpeedL/AccL evidence at leg {cursor + 1}"
                        )
                    self.report["verified_50_30_legs"] += 1
                previous_ms = self.last_waypoint_ms = sample["timestamp_ms"]
                if self.phase == "position":
                    if pending is not None:
                        raise RuntimeError("Previous point has no measured lift")
                    pending = dict(
                        round=self.round_number,
                        motion_id=mid,
                        index=self.index,
                        nominal_m=step["tcp_m"],
                        feature_m=self.plan["board"]["reference"]["xyz"][self.index],
                        point_distance_mm=self.plan["board"].get("point_distance_mm", 0.0),
                        measured_tcp_m=actual,
                        timestamp_ms=previous_ms,
                        joints=sample["positions"],
                        contact_verified=False,
                    )
                    # Buffered images are for operator context, not synchronized metrology.
                    pending["images"] = {}
                    for name, frame in (("overview", self.overview), ("wrist", self.wrist_frame)):
                        if frame is not None:
                            file = f"round-{self.round_number}-{self.index}-{name}.jpg"
                            if not cv2.imwrite(str(self.folder / file), frame.image):
                                raise OSError("Cannot save observation")
                            pending["images"][name] = file
                elif self.phase == "lift":
                    if pending is None or pending["index"] != self.index:
                        raise RuntimeError("Lift does not match the preceding point")
                    pending.update(returned_tcp_m=actual, lift_timestamp_ms=previous_ms)
                    self.rows.append(pending)
                    pending = None
                    self.persist()
                    print(
                        f"Round {self.round_number}/{self.rounds}, corner {self.index}: positioned and lifted ({len(self.rows)}/{self.rounds * self.report['points_per_round']})",
                        flush=True,
                    )
                cursor += 1
            if reply["status"] == "succeeded":
                break
            self.abort.wait(0.08)
        if cursor != len(steps) or pending is not None:
            raise RuntimeError("Incomplete measured path")
        self.generation += 2
        self.q = steps[-1]["positions"]
        actual = self.settled()
        if (
            actual["timestamp_ms"] < previous_ms
            or actual["last_motion"]["id"] != mid
            or actual["last_motion"]["status"] != "succeeded"
            or actual["last_motion"]["firmware_status"] != "succeeded"
        ):
            raise RuntimeError("Unconfirmed final controller result")
        self.event(
            "returned",
            motion_id=mid,
            positions=actual["positions"],
            status="succeeded",
            timestamp_ms=actual["timestamp_ms"],
        )
        # This is measured motion completion, separate from camera health,
        # round validation and the subsequent stop/release outcome.
        if self.round_number == self.rounds:
            self.report["motion_completed"] = True
        return actual

    def run(self):
        if not self.position_only:
            self.spring = self.spring.archive(self.folder, self.plan)
            self.trace = ContactTrace(self.folder, self.plan, self.spring)
        threads = [
            threading.Thread(target=fn, daemon=True) for fn in (self.observe_usb, self.watch)
        ]
        self.persist()
        for thread in threads:
            thread.start()
        try:
            deadline = time.monotonic() + 2
            while self.overview is None:
                self.guard()
                if time.monotonic() > deadline:
                    raise RuntimeError("No USB overview")
                self.abort.wait(0.01)
            if not self.position_only:
                self.free("start")
            self.check_board("start")
            self.report["status"] = "executing"
            self.persist()
            self.begin()
            self.settled()
            self.run_rounds()
            self.state()
        except BaseException as exc:
            self.report["error"] = str(exc)
            self.abort.set()
        finally:
            self.report.update(status="stopping", phase=self.phase, index=self.index)
            self.stop()
            with self.observer_lock:
                self.stopped.set()
            for thread in threads:
                thread.join(timeout=4)
            if any(t.is_alive() for t in threads):
                self.report["observer_cleanup_error"] = "Observer cleanup not confirmed"
                self.fault = self.fault or self.report["observer_cleanup_error"]
            if self.fault:
                self.report["monitor_error"] = self.fault
            ok = (
                not self.fault
                and not self.abort.is_set()
                and self.report.get("stop_confirmed")
                and len(self.rows) == self.rounds * len(self.plan["board"]["targets"])
                and self.report["completed_rounds"] == self.rounds
                and model.near(self.report["final"], self.plan["start"])
                and self.report["final_generation"] == self.generation + 1
            )
            self.report["status"] = "interrupted"
            if ok:
                # A crash before the on-disk check must not leave a successful strict result.
                if self.strict_rates or not self.position_only:
                    self.report["status"] = "verifying"
                else:
                    self.report["status"] = "completed"
                    key = "position_verified" if self.position_only else "contact_verified"
                    self.report[key] = self.plan["mode"] == "hardware"
            self.persist()
        if not ok:
            raise RuntimeError(
                self.report.get("stop_error")
                or self.fault
                or self.report.get("error")
                or "Final verification failed"
            )
        return self.report


def execute(plan, client, top, wrist, usb, spring, board, folder, bound):
    run = Run(plan, client, top, wrist, usb, spring, board, folder, bound)

    def cancel(*_):
        run.abort.set()

    previous = {sig: signal.signal(sig, cancel) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        return run.run()
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)
