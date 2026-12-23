"""Explicit, lease-scoped use of the controller's per-frame velocity monitor."""

import copy
import math
import time

SETTING = "motion.motor_velocity_guard"


class GuardFault(RuntimeError):
    pass


class MotorVelocityGuard:
    """Record before changing settings; restore only our own acknowledged change.

    This requests a controller monitor, not a physical velocity limiter. Import,
    construction and passive observation never configure or enable a robot.
    """

    def __init__(self, limit, owner, report, save, *, post_stop_observation_s=5.0):
        if (
            type(post_stop_observation_s) not in (int, float)
            or not math.isfinite(post_stop_observation_s)
            or not 5 <= post_stop_observation_s <= 30
        ):
            raise ValueError("post-stop observation must be within 5..30 seconds")
        self.limit, self.owner, self.report, self.save = limit, owner, report, save
        self.post_stop_observation_s = float(post_stop_observation_s)
        self.attempted = False
        self.active = False
        self.before = None
        self.generation = None
        self.stopped_anchor = None
        self.stopped_event = None

    def _owned(self, state):
        lease = state["control_lease"]
        if not lease["active"] or lease["owner"] != self.owner:
            raise GuardFault("motor monitor ownership lost; no settings overwrite")

    def arm(self, robot):
        state = robot.state()
        self._owned(state)
        settings = robot.settings()
        state = robot.state()
        self._owned(state)
        guard = state.get("motor_velocity_guard", {})
        if (
            SETTING not in settings["values"]
            or settings["values"][SETTING] is not None
            or not guard.get("available")
            or guard.get("armed")
            or state["mode"] != "idle"
            or state.get("errors")
        ):
            raise GuardFault("motor monitor requires an idle robot and disabled monitor")
        self.before = copy.deepcopy(settings)
        self.generation = guard["generation"] + 1
        self.attempted = True
        self.report["motor_velocity_guard"] = {
            "status": "arming",
            "restore_required": True,
            "requested_limit_rad_s": self.limit,
            "before_settings": self.before,
            "before_monitor": copy.deepcopy(guard),
            "expected_generation": self.generation,
            "post_stop": [],
        }
        self.save()
        robot.configure_settings({SETTING: self.limit}, revision=settings["revision"])
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline:
            state = robot.state()
            self._owned(state)
            guard = state.get("motor_velocity_guard", {})
            self.report["motor_velocity_guard"]["arming_monitor"] = copy.deepcopy(guard)
            self.save()
            # ROS service acknowledgement can precede the corresponding ROS state.
            # A fresh ROS message may still describe the previous generation,
            # including its historical latched event. It cannot acknowledge or
            # reject this arm request. Wait without sending motion commands.
            generation = guard.get("generation")
            if type(generation) is int and generation < self.generation:
                time.sleep(0.01)
                continue
            if generation != self.generation:
                raise GuardFault("motor monitor generation changed during arming")
            if guard.get("event") is not None:
                raise GuardFault("motor monitor triggered before sampling")
            if guard.get("ready"):
                self.check(state)
                self.active = True
                self.report["motor_velocity_guard"]["status"] = "armed"
                self.save()
                return
            time.sleep(0.01)
        raise GuardFault("motor monitor did not acknowledge fresh motor frames")

    def check(self, state):
        guard = state.get("motor_velocity_guard", {})
        if (
            not guard.get("available")
            or not guard.get("armed")
            or not guard.get("ready")
            or guard.get("limit_rad_s") != self.limit
            or guard.get("generation") != self.generation
            or guard.get("event") is not None
        ):
            self.report["motor_velocity_guard"]["failure_monitor"] = copy.deepcopy(guard)
            self.save()
            raise GuardFault("motor monitor triggered, changed or lost fresh feedback")

    def _stopped(self, state, *, require_idle=False, allow_pending_native=False):
        """Verify stopped commands, including our own latched monitor fault.

        A controller can keep reporting fault after stop until its monitor is
        cleared. This does not authorize clearing unrelated faults or changing
        targets, nor does a zero command prove physical immobility.
        """
        self._owned(state)
        guard = state.get("motor_velocity_guard", {})
        event = guard.get("event") if guard.get("armed") else None
        idle = state.get("mode") == "idle" and state.get("errors") == []
        matching_fault = (
            not require_idle
            # stop() may report idle before the next tick restores fault mode;
            # the latched event and its sole error remain authoritative.
            and state.get("mode") in {"fault", "idle"}
            and isinstance(event, dict)
            and bool(event.get("reason"))
            and event.get("generation") == self.generation
            and guard.get("generation") == self.generation
            and guard.get("limit_rad_s") == self.limit
            and state.get("errors") == ["Motor velocity guard: " + event["reason"]]
        )
        motion = state.get("motion")
        if (
            not (idle or matching_fault)
            or not state.get("connected")
            or not state.get("enabled")
            or not 0 <= state.get("feedback_age", float("inf")) < 0.1
            or (
                motion is not None
                and motion.get("status") not in {"succeeded", "cancelled", "aborted"}
            )
            or state.get("freedrive", {}).get("active")
            or state.get("operation") is not None
            or (state.get("holding_probe") or {}).get("active")
            or (state.get("holding_damping") or {}).get("active")
            or (state.get("holding_damping") or {}).get("requires_restore")
        ):
            raise GuardFault("fresh stopped feedback missing; retain monitor")
        if event is not None:
            if event.get("generation") != self.generation:
                raise GuardFault("unrelated motor event; retain monitor")
            if self.stopped_event is not None and event != self.stopped_event:
                raise GuardFault("motor event changed after stop; retain monitor")
            self.stopped_event = copy.deepcopy(event)

        target = state.get("target_positions")
        if (
            not isinstance(target, list)
            or not target
            or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in target)
        ):
            raise GuardFault("stopped target unavailable; retain monitor")
        extra = state.get("extra", {})
        driver = extra.get("driver")
        if matching_fault and driver is None:
            raise GuardFault("latched fault requires stopped driver commands; retain monitor")
        if driver is not None and (
            driver.get("mode") != "mit"
            or not driver.get("mit_ready")
            or driver.get("last_error") != ""
        ):
            raise GuardFault("driver commands are not stopped; retain monitor")
        pending_zero = False
        if driver is not None:
            for key in ("mit_target_velocity", "mit_target_torque"):
                values = driver.get(key)
                if (
                    not isinstance(values, list)
                    or len(values) != len(target)
                    or not all(type(v) in (int, float) and math.isfinite(v) for v in values)
                ):
                    raise GuardFault("invalid native stop commands; retain monitor")
                pending_zero = pending_zero or any(values)
        mapping = extra.get("motor_mapping", {})
        declared_actuator = mapping.get("actuator_target")
        if declared_actuator is not None and (
            not isinstance(declared_actuator, list)
            or len(declared_actuator) != len(target)
            or not all(type(v) in (int, float) and math.isfinite(v) for v in declared_actuator)
        ):
            raise GuardFault("invalid declared actuator hold target; retain monitor")
        # A tracking controller freezes this command synchronously. Native ROS
        # telemetry can still describe the preceding command for one publication.
        # Freeze the declared target first; never accept a changing declaration
        # or use a late acknowledgement as evidence that commands were changed.
        native_target = driver.get("mit_target") if driver is not None else None
        pending_native = pending_zero or (
            declared_actuator is not None and native_target != declared_actuator
        )
        anchor = {
            "target_positions": target,
            "frames": state.get("frames"),
            "motion": motion,
            "actuator_target": declared_actuator
            if declared_actuator is not None
            else native_target,
            "position_bias": extra.get("position_integral", {}).get("bias"),
            "mapping_offset": extra.get("motor_mapping", {}).get("offset"),
        }
        if self.stopped_anchor is None:
            self.stopped_anchor = copy.deepcopy(anchor)
        elif anchor != self.stopped_anchor:
            raise GuardFault("held commands changed after stop; retain monitor")
        if pending_native and not allow_pending_native:
            raise GuardFault("native held target not acknowledged; retain monitor")
        return not pending_native

    def finish(self, robot):
        """Called after an owned stop, with lease renewal still running."""
        if not self.attempted:
            return
        record = self.report["motor_velocity_guard"]
        # A completed stop RPC can precede its published ROS state. Read the
        # same server transactionally when supported, rather than interpreting
        # an older running publication as a failed stop.
        query_state = getattr(robot, "query_state", None)
        read_state = query_state if callable(query_state) else robot.state
        record["stop_state_source"] = (
            "transactional read" if callable(getattr(robot, "query_state", None)) else "state"
        )
        acknowledgement_deadline = time.monotonic() + 1
        while True:
            state = read_state()
            observation = {"received_unix": time.time(), "state": state, "acknowledged": False}
            record.setdefault("stop_acknowledgement", []).append(observation)
            self.save()
            acknowledged = self._stopped(state, allow_pending_native=True)
            observation["acknowledged"] = acknowledged
            self.save()
            if acknowledged:
                break
            if time.monotonic() >= acknowledgement_deadline:
                raise GuardFault("native held target acknowledgement timed out; retain monitor")
            time.sleep(0.01)
        started = time.monotonic()
        deadline = started + self.post_stop_observation_s
        # The controller checks every motor frame and latches an event. Keep
        # roughly the same number of full state snapshots for longer windows.
        interval = self.post_stop_observation_s / 100
        record["post_stop_observation_s"] = self.post_stop_observation_s
        record["post_stop_poll_interval_s"] = interval
        while True:
            state = read_state()
            record["post_stop"].append({"received_unix": time.time(), "state": state})
            self.save()
            self._stopped(state)
            record["post_stop_observed_s"] = time.monotonic() - started
            if time.monotonic() >= deadline:
                break
            time.sleep(interval)
        settings = robot.settings()
        state = read_state()
        self._stopped(state)
        guard = state.get("motor_velocity_guard", {})
        expected = dict(self.before["values"], **{SETTING: self.limit})
        if (
            settings["values"] == self.before["values"]
            and not guard.get("armed")
            and guard.get("generation") == self.generation - 1
        ):
            self._stopped(state, require_idle=True)
            record["status"] = "not_applied"
        elif (
            settings["values"] == expected
            and guard.get("armed")
            and guard.get("generation") == self.generation
            and guard.get("limit_rad_s") == self.limit
        ):
            # The triggering event is durable before clearing the live monitor.
            record["before_restore"] = copy.deepcopy(state)
            self.save()
            try:
                robot.configure_settings({SETTING: None}, revision=settings["revision"])
            except Exception as exc:
                record["restore_request_error"] = str(exc)
                self.save()
            # A response timeout is not proof that the setting was unchanged.
            # Reconcile by reading the same generation; never retry the write.
            until = time.monotonic() + 1
            while True:
                values = robot.settings()["values"]
                after = read_state()
                self._owned(after)
                monitor = after.get("motor_velocity_guard", {})
                if (
                    values == self.before["values"]
                    and monitor.get("armed") is False
                    and monitor.get("generation") == self.generation
                ):
                    self._stopped(after, require_idle=True)
                    break
                if (
                    values not in (expected, self.before["values"])
                    or monitor.get("generation") != self.generation
                    or time.monotonic() >= until
                ):
                    raise GuardFault("motor monitor restoration not acknowledged")
                time.sleep(0.01)
            record.update(status="restored", after_restore=after)
        else:
            raise GuardFault("motor monitor/settings changed externally; retain without overwrite")
        self.active = False
        record["restore_required"] = False
        self.save()
