"""Shared action/stream lifecycle for model-specific application controllers.

This mixin owns no hardware transport or trajectory execution loop. It sends
standard ros2_controllers requests; model-specific bases provide frames/planning.
"""

import copy
import time
import uuid

import numpy as np

from .control_lease import control_scope


class Ros2ManagedControllerMixin:
    def _physical_teach(self):
        parent = getattr(super(), "_physical_teach", None)
        if parent is not None:
            return parent()
        physical = self.backend.read().get("physical_teach", {})
        if physical.get("pending"):
            self._cancel()
            self._freedrive = False
            with control_scope(None):
                self.control_lease.external_stop()
        return physical

    def acquire_control(self, owner, ttl_s=3.0):
        with self._lock:
            lease = super().acquire_control(owner, ttl_s)
            try:
                self.backend.watchdog(True)
            except BaseException:
                with control_scope(lease["token"]):
                    self.control_lease.release()
                raise
            return lease

    def release_control(self):
        with self._lock:
            result = super().release_control()
            self.backend.watchdog(False)
            return result

    def _ready(self):
        self.control_lease.require()
        physical = self._physical_teach()
        if physical.get("active"):
            raise RuntimeError("Physical teaching button owns control")
        if physical.get("pending"):
            self.enable()  # A new explicit command recovers, never the old task.
        data = self.backend.read()
        if not data.get("connected") or not data.get("enabled") or data.get("errors"):
            raise RuntimeError("Fresh, enabled, healthy hardware required; enable before motion")
        if not data.get("command_ready"):
            # A normal stop closes the command gate. Recovery is an explicit new
            # command; disabled hardware is never enabled implicitly here.
            self.enable()
            data = self.backend.read()
        if self._freedrive:
            raise RuntimeError("Exit freedrive before motion")
        return data

    def _prepare(self):
        with self._lock:
            data = self._ready()
            if self._plan is not None or self._stream_time is not None:
                raise RuntimeError("Stop the current motion before submitting another plan")
            return np.asarray(data["positions"], dtype=float), self._epoch

    def movej(self, positions, duration=None, *, joint_goal_tolerances=None):
        tolerances = None
        if joint_goal_tolerances is not None:
            if (
                not isinstance(joint_goal_tolerances, list)
                or len(joint_goal_tolerances) != len(self.model.names)
                or any(
                    type(v) not in (int, float) or not np.isfinite(v) or not 0 < v <= 0.1
                    for v in joint_goal_tolerances
                )
                or type(duration) not in (int, float)
                or not np.isfinite(duration)
                or duration <= 0
            ):
                raise ValueError(
                    "per-motion joint tolerances require timed motion and values in (0, 0.1] rad"
                )
            tolerances = np.asarray(joint_goal_tolerances, dtype=float)
        start, epoch = self._prepare()
        return self._submit(
            self.planner.movej(start, positions, duration),
            "movej",
            epoch,
            joint_goal_tolerances=tolerances,
        )

    def _submit(self, plan, kind, epoch, *, joint_goal_tolerances=None, feedback_callback=None):
        with self._lock:
            self._ready()
            if epoch != self._epoch:
                raise RuntimeError("Command state changed while planning")
            selected = (
                self.backend.position_controller
                if plan.duration == 0
                else self.backend.trajectory_controller
            )
            self._action_handle = self._action_result = None
            self._action_succeeded = plan.duration == 0
            self._settled_since = None
            # A request-specific observation envelope never changes controller defaults.
            self._motion_joint_tolerances = np.array(
                self.joint_goal_tolerances
                if joint_goal_tolerances is None
                else joint_goal_tolerances,
                dtype=float,
                copy=True,
            )
            try:
                self.backend.select(selected)
                if plan.duration == 0:
                    self.backend.position(plan.positions[-1])
                else:
                    self._action_handle, self._action_result = self.backend.trajectory(
                        plan,
                        self._motion_joint_tolerances,
                        self.goal_velocity_tolerance,
                        self.goal_timeout,
                        **({"feedback_callback": feedback_callback} if feedback_callback else {}),
                    )
            except Exception:
                # An accepted goal can outlive a lost acknowledgement. Close the
                # hardware gate even when no goal handle was received to cancel.
                self._cancel()
                try:
                    self.backend.hold()
                except Exception:
                    # Do not keep a potentially untracked action alive when its
                    # stop acknowledgement is also missing.
                    self.backend._watchdog_token = None
                raise
            self._plan, self._start = plan, time.monotonic()
            self._q = np.asarray(plan.positions[-1], dtype=float)
            self._motion = dict(
                id=uuid.uuid4().hex,
                kind=kind,
                status="running",
                progress=0.0,
                duration=plan.duration,
                direct_target=plan.duration == 0,
                error=None,
                joint_goal_tolerances=self._motion_joint_tolerances.tolist(),
            )
            self._mode, self._error = kind, None
            self._epoch += 1
            return copy.deepcopy(self._motion)

    def enable(self):
        with self._lock:
            self.control_lease.require()
            if self.backend.read().get("physical_teach", {}).get("active"):
                raise RuntimeError("Physical teaching button owns control")
            self._cancel()
            self.backend.select(None)
            if self.control_lease.snapshot()["active"]:
                self.backend.watchdog(True)
            self.backend.set_enabled(True)
            self._q = np.asarray(self.backend.read()["positions"], dtype=float)
            self._mode, self._error, self._freedrive = "idle", None, False
            return self.state()

    def disable(self):
        with self._lock:
            self.control_lease.require()
            self._cancel()
            self.backend.set_enabled(False)
            self._mode, self._freedrive = "disabled", False
            return self.state()

    def stop(self):
        with self._lock:
            self.control_lease.external_stop()
            self._cancel()
            self._action_handle = self._action_result = None
            self.backend.hold()
            self._q = np.asarray(self.backend.read()["positions"], dtype=float)
            self._freedrive, self._mode = False, "idle"
            return self.state()

    def freedrive(self, enabled):
        if type(enabled) is not bool:
            raise ValueError("freedrive must be boolean")
        with self._lock:
            self.control_lease.require()
            if not enabled and not self.backend.read().get("freedrive", {}).get("active"):
                self._freedrive = False
                if self._mode == "freedrive":
                    self._mode = "idle"
                return self.state()  # Already stopped; exiting never re-arms hardware.
            self._ready() if not self._freedrive else None
            self._cancel()
            self.backend.set_freedrive(enabled)
            self._freedrive = enabled
            self._mode = "freedrive" if enabled else "idle"
            self._q = np.asarray(self.backend.read()["positions"], dtype=float)
            return self.state()

    def servo_joints(self, positions):
        q = self.planner.joints(positions)
        with self._lock:
            data = self._ready()
            if self._plan is not None:
                raise RuntimeError("Stop the planned motion before streaming")
            if self._stream_time is None:
                self.backend.select(self.backend.position_controller)
                self._q = np.asarray(data["positions"], dtype=float)
            self._stream_goal, self._twist = q, None
            self._stream_time = time.monotonic()
            self._mode = "servo_joints"
            return {"accepted": True}

    def servo_twist(self, linear, angular, frame="base"):
        from .motion_planning import vector

        if frame not in {"base", "tool", "reference"}:
            raise ValueError("twist frame must be base, tool or reference")
        v, w = vector(linear, 3, "linear"), vector(angular, 3, "angular")
        with self._lock:
            data = self._ready()
            if self._plan is not None:
                raise RuntimeError("Stop the planned motion before streaming")
            if self._stream_time is None:
                self.backend.select(self.backend.position_controller)
                self._q = np.asarray(data["positions"], dtype=float)
            if frame == "reference":
                v, w = self._reference_frame[:3, :3] @ v, self._reference_frame[:3, :3] @ w
                frame = "base"
            self._twist, self._stream_time = (v, w, frame), time.monotonic()
            self._mode = "servo_twist"
            return {"accepted": True}

    def state(self):
        with self._lock:
            measured = self.backend.read()
            result = self._state_from_feedback(measured)
            result["control_rate_hz"] = measured.get("control_rate_hz", 0.0)
            result["backend"] = (
                "hardware" if measured.get("backend") == "ros2_control_hardware" else "simulation"
            )
            result["control_framework"] = "ros2_control"
            if "target_positions" in measured:
                result["target_positions"] = measured["target_positions"]
                result["target_tcp_pose"] = self.model.pose(measured["target_positions"])
            for field in ("target_velocities", "target_accelerations", "target_monotonic_time"):
                if field in measured:
                    result[field] = measured[field]
            result["freedrive"] = measured.get(
                "freedrive", {"active": False, "available": True, "confirmed": False}
            )
            result["ros2_control"] = measured.get("ros2_control", {})
            result["impedance"] = measured.get("impedance", {})
            if measured.get("physical_teach", {}).get("pending") or measured.get("errors"):
                result["mode"] = measured.get("mode", "fault")
            return result

    def info(self):
        data = super().info()
        measured = self.backend.read()
        data["backend"] = (
            "hardware" if measured.get("backend") == "ros2_control_hardware" else "simulation"
        )
        data["control_framework"] = "ros2_control"
        data["position_source"] = measured.get("position_source")
        data["joint_goal_tolerances"] = self.joint_goal_tolerances.tolist()
        data["calibration_available"] = False
        data["capabilities"] = [
            "ros2_control",
            "cartesian_path_preview",
            "trajectory",
            "movej",
            "per_motion_joint_tolerance",
            "movel",
            "movec",
            "servo_joints",
            "servo_pose",
            "servo_twist",
            "freedrive",
            "direct_joint_target",
            "optional_joint_velocity_limits",
            "tool_configuration",
            "reference_frame",
            "control_lease",
            "runtime_joint_impedance_parameters",
        ]
        if not measured.get("freedrive", {}).get("available", False):
            data["capabilities"].remove("freedrive")
        if not measured.get("impedance"):
            data["capabilities"].remove("runtime_joint_impedance_parameters")
        data["ros2_control"] = dict(
            manager=self.backend.namespace + "/controller_manager",
            trajectory=self.backend.namespace
            + "/"
            + self.backend.trajectory_controller
            + "/follow_joint_trajectory",
            positions=self.backend.namespace + "/" + self.backend.position_controller + "/commands",
            impedance_parameters=self.backend.namespace + "/hardware/set_parameters_atomically",
        )
        if not measured.get("impedance"):
            data["ros2_control"].pop("impedance_parameters")
        return data

    def _tick(self, now, dt):
        with self._lock:
            physical = self._physical_teach()
            if physical.get("pending"):
                self._action_handle = self._action_result = None
                return
            if self.control_lease.take_expiration():
                self.stop()
                return
            if self.control_lease.snapshot()["active"]:
                self.backend.heartbeat()
            data = self.backend.read()
            if (
                not data.get("connected")
                or data.get("errors")
                or not data.get("enabled")
                or not data.get("command_ready")
            ):
                if self._plan is not None or self._stream_time is not None or self._freedrive:
                    self._cancel()
                    self._record("aborted", "Hardware command gate closed")
                    self._action_handle = self._action_result = None
                    self._freedrive, self._mode = False, "idle"
                    with control_scope(None):
                        self.control_lease.external_stop()
                    self.backend.hold()
                return
            if self._stream_time is not None:
                if now - self._stream_time > self.stream_timeout:
                    self.stop()
                    return
                goal = self._stream_goal
                if self._twist is not None:
                    v, w, frame = self._twist
                    rotation = self.model.forward(self._q)[:3, :3]
                    twist = np.r_[rotation @ v, rotation @ w] if frame == "tool" else np.r_[v, w]
                    jacobian = self.model.jacobian(self._q)
                    velocity = jacobian.T @ np.linalg.solve(
                        jacobian @ jacobian.T + 1e-6 * np.eye(6), twist
                    )
                    goal = self.planner.joints(self._q + velocity * dt)
                delta = np.asarray(goal) - self._q
                scale = max(1.0, float(np.max(np.abs(delta) / (self.planner.velocity * dt))))
                self._q = self._q + delta / scale
                self.backend.position(self._q)
            if self._plan is None:
                return
            if self._action_result is not None and self._action_result.done():
                result = self._action_result.result()
                self._action_result = None
                if result.status != 4 or result.result.error_code != 0:
                    self._record(
                        "aborted",
                        result.result.error_string or f"ROS action status {result.status}",
                    )
                    self._plan = None
                    self.backend.hold()
                    return
                self._action_succeeded = True
            elapsed = now - self._start
            self._motion["progress"] = (
                1.0 if self._plan.duration == 0 else min(1.0, elapsed / self._plan.duration)
            )
            settled = (
                self._action_succeeded
                and np.all(
                    np.abs(np.asarray(data["positions"]) - self._q) <= self._motion_joint_tolerances
                )
                and max(abs(x) for x in data["velocities"]) <= self.goal_velocity_tolerance
            )
            self._settled_since = (self._settled_since or now) if settled else None
            if self._settled_since and now - self._settled_since >= self.goal_settle_time:
                self._record("succeeded")
                self._plan, self._mode = None, "idle"
            elif elapsed > self._plan.duration + self.goal_timeout + self.goal_settle_time:
                self._record("aborted", "Measured goal did not settle before timeout")
                self._plan = None
                self.backend.hold()

    def _run(self):
        previous = time.monotonic()
        next_publication = previous
        previous_publication = None
        tick_sequence = publication_sequence = 0
        publication_period = getattr(self, "_state_publication_period_s", 0.0)
        while not self._closed.wait(0.01):
            now = time.monotonic()
            tick_sequence += 1
            try:
                self._tick(now, min(0.05, max(0.001, now - previous)))
                tick_finished = time.monotonic()
                # The watchdog/action loop keeps its original cadence. A model
                # adapter may avoid publishing duplicate large hardware histories
                # faster than that hardware's state source updates.
                if now >= next_publication:
                    state = self.state()
                    publication_sequence += 1
                    state["application_observation"] = dict(
                        tick_sequence=tick_sequence,
                        publication_sequence=publication_sequence,
                        tick_interval_s=now - previous,
                        publication_interval_s=0.0
                        if previous_publication is None
                        else now - previous_publication,
                    )
                    previous_publication = now
                    state_finished = time.monotonic()
                    self.backend.publish_state(state)
                    published = time.monotonic()
                    if published - now > 0.05 and hasattr(self.backend, "node"):
                        self.backend.node.get_logger().warning(
                            "Slow application observation/publication: "
                            f"source_unix={state.get('timestamp')}, "
                            f"tick_s={tick_finished - now:.9f}, "
                            f"state_s={state_finished - tick_finished:.9f}, "
                            f"publish_s={published - state_finished:.9f}"
                        )
                    next_publication = now + publication_period
            except Exception as error:
                with self._lock:
                    self._error = str(error)
                    self._record("aborted", str(error))
                    self._plan = self._stream_time = None
                try:
                    self.backend.hold()
                except Exception:
                    pass  # Hardware independently closes its gate on local faults.
            previous = now

    def close(self):
        self._closed.set()
        if self._thread:
            self._thread.join(timeout=6.0)
