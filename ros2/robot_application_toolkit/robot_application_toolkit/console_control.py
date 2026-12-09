"""Explicit browser-owned teaching sessions over ROS, with an independent watchdog.

No device is enabled by construction, acquisition or a heartbeat. Stopping a session
uses the controller's external-stop semantics to revoke its token, including commands
that might already be waiting in a service executor. No unknown command is retried.
"""

import copy
import math
import secrets
import threading
import time
import uuid


class ObservationNotSettled(RuntimeError):
    """The observation hold was not submitted because measured motion continues."""


def fresh_state(client, mode, *, require_healthy=True):
    state = client.state()
    backend = "sim" if state.get("backend") == "simulation" else state.get("backend")
    timestamp = state.get("timestamp")
    if timestamp is not None and (
        type(timestamp) not in (int, float)
        or not math.isfinite(timestamp)
        or not -0.5 <= time.time() - timestamp < 0.2
    ):
        raise RuntimeError(
            "robot source timestamp is invalid or stale: "
            f"timestamp={timestamp}, now={time.time()}, "
            f"feedback_age={state.get('feedback_age')}"
        )
    if (
        backend != mode
        or state.get("connected") is not True
        or (require_healthy and (state.get("errors") or state.get("mode") == "fault"))
        or not 0 <= state.get("feedback_age", math.inf) < 0.2
    ):
        raise RuntimeError(
            "fresh, fault-free feedback in the selected mode is required: "
            f"backend={backend}, connected={state.get('connected')}, "
            f"mode={state.get('mode')}, feedback_age={state.get('feedback_age')}, "
            f"errors={state.get('errors')}"
        )
    return state


def physical_teaching_released(state):
    physical = state.get("physical_teach") or {}
    hardware = state.get("ros2_control") or {}
    return (
        state.get("mode") == "physical_teach_released"
        and physical.get("active") is False
        and physical.get("pending") is True
        and state.get("command_ready") is False
        and hardware.get("armed") is False
        and hardware.get("claimed") is False
    )


class ConsoleControl:
    def __init__(self, client, mode, *, clock=time.monotonic):
        self.client, self.mode, self.clock = client, mode, clock
        self.owner = "calibration_console_" + uuid.uuid4().hex
        self.lock = threading.RLock()
        self.commands = threading.Lock()
        self.cancel = threading.Event()
        self.closed = threading.Event()
        self.session = None
        self.frames = None
        self.heartbeat_at = self.renewed_at = 0
        self.fault = None
        self.stopping = False
        self.epoch = 0
        self.info = None
        self.watchdog = threading.Thread(target=self._watch, daemon=True)
        self.watchdog.start()

    def snapshot(self):
        with self.lock:
            return dict(
                active=self.session is not None and not self.cancel.is_set(),
                owner=self.owner if self.session else None,
                stopping=self.stopping,
                fault=self.fault,
                heartbeat_age_s=None if not self.session else self.clock() - self.heartbeat_at,
            )

    def acquire(self, *, interlock_confirmed):
        if interlock_confirmed is not True:
            raise ValueError("confirm the robot and clear workspace before taking control")
        with self.commands:
            with self.lock:
                if self.closed.is_set() or self.session is not None or self.stopping:
                    raise RuntimeError("a teaching session already exists")
                if self.fault:
                    raise RuntimeError(
                        "inspect the robot and explicitly acknowledge recovery first"
                    )
                epoch = self.epoch
            state = fresh_state(self.client, self.mode)
            if (
                state["mode"] not in {"idle", "disabled"} and not physical_teaching_released(state)
            ) or state["control_lease"]["active"]:
                raise RuntimeError("robot must be idle and unowned")
            self.info = self.client.info()
            self.client.acquire_control(self.owner, ttl_s=3)
            deadline = self.clock() + 1
            while True:
                state = fresh_state(self.client, self.mode)
                if state["control_lease"].get("owner") == self.owner:
                    break
                if self.clock() >= deadline:
                    self.fault = "control acknowledgement missing; inspect lease before recovery"
                    raise RuntimeError(self.fault)
                time.sleep(0.01)
            with self.lock:
                if epoch != self.epoch or self.closed.is_set():
                    self.stop("acquisition interrupted by stop")
                    raise RuntimeError("acquisition interrupted by stop")
                self.frames = copy.deepcopy(state["frames"])
                self.session = secrets.token_urlsafe(24)
                self.heartbeat_at = self.renewed_at = self.clock()
                self.cancel.clear()
                return self.session

    def heartbeat(self, session):
        with self.lock:
            self._session(session)
            self.heartbeat_at = self.clock()

    def _session(self, session):
        if (
            not self.session
            or not isinstance(session, str)
            or not secrets.compare_digest(session, self.session)
            or self.cancel.is_set()
            or self.clock() - self.heartbeat_at > 1.5
        ):
            raise RuntimeError(
                "teaching session missing, expired or interrupted: "
                f"heartbeat_age={self.clock() - self.heartbeat_at:.3f}s, "
                f"active={self.session is not None}, cancelled={self.cancel.is_set()}"
            )

    def check(self, session, *, enabled=True, idle=False):
        with self.lock:
            self._session(session)
        state = fresh_state(self.client, self.mode)
        if state["frames"] != self.frames:
            raise RuntimeError("robot coordinate configuration changed")
        lease = state["control_lease"]
        if not lease["active"] or lease.get("owner") != self.owner:
            raise RuntimeError("teaching control ownership lost")
        if enabled and (state.get("enabled") is not True or not state.get("command_ready")):
            raise RuntimeError("explicitly enable the robot before teaching motion")
        if (
            idle
            and state["mode"] not in {"idle", "disabled"}
            and not (not enabled and physical_teaching_released(state))
        ):
            raise RuntimeError("robot must be idle")
        return state

    def execute(self, session, operation, payload=None):
        """A small teaching allowlist; long replay orchestration stays in the application."""
        payload = payload or {}
        if operation not in {
            "enable",
            "disable",
            "freedrive",
            "joint_step",
            "move_pose",
            "move_joints",
            "hold_observation",
            "twist",
        }:
            raise ValueError("unsupported teaching operation")
        with self.commands:
            state = self.check(
                session,
                enabled=operation not in {"enable", "disable"},
                idle=operation
                in {"enable", "joint_step", "move_pose", "move_joints", "hold_observation"}
                or (operation == "freedrive" and payload.get("enabled") is True),
            )
            info = self.info
            if operation in {"enable", "disable"}:
                return getattr(self.client, operation)()
            if operation == "freedrive":
                if "freedrive" not in info["capabilities"]:
                    raise RuntimeError("this controller does not support freedrive")
                if type(payload.get("enabled")) is not bool:
                    raise ValueError("freedrive enabled must be boolean")
                return self.client.freedrive(payload["enabled"])
            if state["mode"] == "freedrive":
                raise RuntimeError("exit freedrive before another teaching operation")
            if operation == "hold_observation":
                if "ros2_control" not in info["capabilities"]:
                    raise ValueError(
                        "measured observation hold requires the standard controller backend"
                    )
                velocity = state.get("velocities")
                if (
                    not isinstance(velocity, list)
                    or len(velocity) != len(state["joint_names"])
                    or any(type(v) not in (int, float) or not math.isfinite(v) for v in velocity)
                ):
                    raise RuntimeError("valid measured velocity required before observation hold")
                if max(abs(v) for v in velocity) > 0.02:
                    raise ObservationNotSettled(
                        "wait for the sampling motion to settle before observation hold"
                    )
                # Retarget the same trajectory controller to the measured position.
                # Switching controllers here blocks feedback during the synchronous
                # manager transaction; no switch is needed for a stationary target.
                # Completion and the subsequent stationary image window are distinct.
                motion = self.client.movej(state["positions"], duration=0.3)
                return {
                    **motion,
                    "measured_target": {
                        "positions": list(state["positions"]),
                        "joint_names": list(state["joint_names"]),
                        "timestamp": state.get("timestamp"),
                        "frames": copy.deepcopy(state["frames"]),
                    },
                }
            if operation == "move_joints":
                target, names = payload.get("positions"), payload.get("joint_names")
                if (
                    names != state["joint_names"]
                    or not isinstance(target, list)
                    or len(target) != len(names)
                ):
                    raise ValueError("recorded joints must match current joint identities")
                for position, limit in zip(target, info["joint_limits"]):
                    if (
                        type(position) not in (int, float)
                        or not math.isfinite(position)
                        or not limit["lower"] <= position <= limit["upper"]
                    ):
                        raise ValueError("recorded joint target exceeds controller limits")
                # The robot plans and executes the timed joint motion through its native
                # trajectory controller; the calibration node never streams setpoints.
                duration = max(
                    1.0, 1.875 * max(abs(a - b) for a, b in zip(target, state["positions"])) / 0.1
                )
                options = {}
                if "joint_goal_tolerances" in payload:
                    tolerances = payload["joint_goal_tolerances"]
                    if "per_motion_joint_tolerance" not in info["capabilities"]:
                        raise ValueError(
                            "controller does not support per-motion observation tolerances"
                        )
                    if (
                        not isinstance(tolerances, list)
                        or len(tolerances) != len(names)
                        or any(
                            type(v) not in (int, float) or not math.isfinite(v) or not 0 < v <= 0.1
                            for v in tolerances
                        )
                    ):
                        raise ValueError("observation joint tolerances must be in (0, 0.1] rad")
                    options["joint_goal_tolerances"] = list(tolerances)
                return self.client.movej(target, duration=duration, **options)
            if operation == "joint_step":
                index, delta = payload.get("joint"), payload.get("delta")
                if (
                    type(index) is not int
                    or not 0 <= index < len(state["positions"])
                    or type(delta) not in (int, float)
                    or not math.isfinite(delta)
                    or not 0 < abs(delta) <= 0.03
                ):
                    raise ValueError("joint step must be within 0.03 rad on a declared joint")
                target = list(state["positions"])
                target[index] += delta
                limit = info["joint_limits"][index]
                if not limit["lower"] <= target[index] <= limit["upper"]:
                    raise ValueError("joint step exceeds controller limits")
                return self.client.movej(target, duration=1)
            if operation == "move_pose":
                from .tool_geometry import pose_matrix

                pose = payload["pose"]
                pose_matrix(pose)
                lower, upper = payload["workspace_min"], payload["workspace_max"]
                if (
                    len(lower) != 3
                    or len(upper) != 3
                    or any(
                        type(v) not in (int, float) or not math.isfinite(v)
                        for v in [*lower, *upper]
                    )
                ):
                    raise ValueError("finite workspace bounds required")
                for position in (state["tcp_pose"]["position"], pose["position"]):
                    if not all(
                        lo < hi and lo <= p <= hi for p, lo, hi in zip(position, lower, upper)
                    ):
                        raise ValueError("current or target pose outside confirmed workspace")
                return self.client.movel(pose, speed=0.01, angular_speed=0.08)
            linear, angular = payload["linear"], payload["angular"]
            for values, limit in ((linear, 0.01), (angular, 0.08)):
                if (
                    len(values) != 3
                    or any(type(v) not in (int, float) or not math.isfinite(v) for v in values)
                    or math.sqrt(sum(v * v for v in values)) > limit + 1e-9
                ):
                    raise ValueError("teaching twist exceeds configured speed")
            return self.client.servo_twist(linear, angular, frame="base")

    def stop(self, reason=None, *, external=False):
        """Cancel first, then revoke only our current lease using a separate ROS executor."""
        with self.lock:
            self.cancel.set()
            self.epoch += 1
            if self.stopping:
                return
            self.stopping = True
            if reason:
                self.fault = reason
        try:
            with self.client.fork(timeout=0.7) as cleanup:
                state = cleanup.query_state()
                lease = state["control_lease"]
                if external or (lease["active"] and lease.get("owner") == self.owner):
                    cleanup.control_token = None
                    cleanup.stop()
                    state = cleanup.query_state()
                    if state["control_lease"]["active"] or (
                        state.get("mode")
                        not in {
                            "idle",
                            "disabled",
                            "fault",
                        }
                        and not physical_teaching_released(state)
                    ):
                        raise RuntimeError("stop/revocation not confirmed")
        except Exception as exc:
            with self.lock:
                self.fault = "cleanup_failed: " + str(exc)
        finally:
            with self.lock:
                self.session = None
                self.client.control_token = None
                self.stopping = False

    def acknowledge(self):
        with self.commands:
            with self.lock:
                if self.session or self.stopping:
                    raise RuntimeError("stop the teaching session before recovery")
            state = fresh_state(self.client, self.mode)
            if state["control_lease"]["active"] or (
                state["mode"] not in {"idle", "disabled"} and not physical_teaching_released(state)
            ):
                raise RuntimeError("inspect and restore an idle, unowned controller first")
            with self.lock:
                self.fault = None
            return {"recovered": True, "motion_resumed": False}

    def _watch(self):
        while not self.closed.wait(0.1):
            with self.lock:
                session = self.session
                should_renew = self.clock() - self.renewed_at >= 0.5
            if not session or self.cancel.is_set():
                continue
            try:
                self.check(session, enabled=False)
                if should_renew:
                    self.client.renew_control(ttl_s=3)
                    self.renewed_at = self.clock()
            except Exception as exc:
                self.stop(str(exc))

    def close(self):
        if self.session:
            self.stop("console closed")
        self.closed.set()
        self.watchdog.join(timeout=3)
