"""Passive teaching and explicit, cancellable robot-owned sampling sequences."""

import copy
import hashlib
import json
import math
import threading
import time

from robot_application_toolkit.console_control import fresh_state
from robot_application_toolkit.sampling import observation_envelope, observation_targets
from robot_calibration.geometry import pose_distance
from robot_calibration.sessions import RobotNotStationary, atomic_json, validate_capture_state
from robot_calibration.teaching import (
    measured_point,
    sample_path,
    select_path,
    validate_waypoints,
)


class TeachingWorkflow:
    def _teaching_source(self, identity, payload):
        return self.store.read(identity), (
            self.store.directory(identity) / "teaching.json"
        ).read_bytes()

    def _teaching_target(self, value):
        return self.store.create(
            **{
                k: value[k]
                for k in (
                    "robot_id",
                    "camera_id",
                    "pattern",
                    "calibration_mode",
                    "frames",
                    "board_frame",
                    "setup_id",
                )
            },
            scara=value.get("scara"),
            intrinsics_source=value.get("intrinsics_source"),
            name=value["name"][:105] + " · 自动采集",
        )

    def _validate_teaching_solve(self, points):
        if not points:
            raise ValueError("automatic calibration needs recorded positions")

    def teaching_load(self, identity):
        path = self.store.directory(identity) / "teaching.json"
        self.teaching = json.loads(path.read_text()) if path.exists() else None
        if self.teaching and self.teaching["status"] == "recording":
            self.teaching.update(
                status="interrupted", error="recording process ended; no automatic continuation"
            )
            self.teaching_save()
        if self.teaching and self.teaching["status"] == "interrupted":
            # Older versions conflated interrupted recording with failed playback.
            # Only persisted evidence of a complete playback plan permits reuse.
            events = self.store.read(identity).get("events", [])
            if any(e["kind"] == "automatic_capture_started" for e in events) and any(
                e["kind"] == "automatic_capture_failed" for e in events
            ):
                self.teaching["status"] = "capture_failed"
                self.teaching_save()

    def teaching_save(self):
        with self.lock:
            if self.teaching:
                atomic_json(
                    self.store.directory(self.teaching["session_id"]) / "teaching.json",
                    self.teaching,
                )

    def teaching_summary(self):
        with self.lock:
            if not self.teaching:
                return None
            data = self.teaching
            points = data["recorded"]
            stride = max(1, math.ceil(len(points) / 600))
            path = points[::stride]
            if points and (not path or path[-1] is not points[-1]):
                path = [*path, points[-1]]
            return copy.deepcopy(
                {k: v for k, v in data.items() if k != "recorded"}
                | {"recorded_count": len(points), "path": [p["pose"]["position"] for p in path]}
            )

    def teaching_command(self, action, payload):
        if self.worker and self.worker.is_alive():
            raise RuntimeError("finish the active calibration job before changing teaching data")
        identity = self.active_session
        value = self.store.read(identity)
        if value.get("calibration_mode") == "intrinsic":
            raise ValueError("robot teaching requires a hand-eye session")
        if (
            payload.get("session_id") != identity
            or payload.get("robot_id") != value["robot_id"]
            or payload.get("camera_id") != value["camera_id"]
        ):
            raise ValueError("selected robot/camera must match the teaching session")
        client = self._robot(value["robot_id"])
        if action == "record_stop":
            self.record_stop.set()
            if self.record_thread:
                self.record_thread.join(timeout=3)
                if self.record_thread.is_alive():
                    raise RuntimeError("recording is still stopping")
            return self.teaching_summary()
        if self.record_thread and self.record_thread.is_alive():
            raise RuntimeError("finish continuous recording before changing teaching data")
        if action == "record_clear":
            self.teaching = None
            # Keep previous evidence as a timestamped revision rather than deleting it.
            path = self.store.directory(identity) / "teaching.json"
            if path.exists():
                path.rename(path.with_name(f"teaching_{time.time_ns()}.json"))
            return {"cleared": True}
        if action == "import_teaching":
            source_id = payload.get("source_session")
            if source_id == identity or self.teaching:
                raise ValueError("import into a new session without teaching records")
            source, raw = self._teaching_source(source_id, payload)
            for name in ("robot_id", "camera_id"):
                if source[name] != value[name]:
                    raise ValueError("trajectory source robot, camera and coordinates must match")
            reproject = source["frames"] != value["frames"]
            if reproject and payload.get("reproject_model") is not True:
                raise ValueError(
                    "trajectory coordinates changed; explicitly reproject the model or record a new path"
                )
            data = json.loads(raw)
            if data["status"] not in {"recorded", "sampled", "captured", "capture_failed"}:
                raise ValueError("finish or inspect interrupted source recording before import")
            if not data["recorded"]:
                raise ValueError("source trajectory is empty")
            state = fresh_state(client, self.mode)
            measured_point(state, mode=self.mode, frames=value["frames"])
            if any(p["joint_names"] != state["joint_names"] for p in data["recorded"]):
                raise ValueError("source trajectory joint identity differs from current robot")
            if reproject:
                from robot_application_toolkit.sampling import reproject_recorded_path

                code, model, _ = self.get(
                    f"/calibration-assets/robot/{value['robot_id']}/model.urdf"
                )
                if code != 200:
                    raise ValueError("current robot model is unavailable")
                data["recorded"] = reproject_recorded_path(
                    model, client.info(), source["frames"], value["frames"], data["recorded"]
                )
                data["waypoints"] = []
                data["revision"] += 1
                data["model_reprojection"] = dict(
                    source_frames=source["frames"],
                    frames=value["frames"],
                    model_sha256=hashlib.sha256(model).hexdigest(),
                )
            data.update(
                session_id=identity,
                frames=copy.deepcopy(value["frames"]),
                source_session=source_id,
                source_teaching_sha256=hashlib.sha256(raw).hexdigest(),
                status="sampled" if data["waypoints"] else "recorded",
            )
            data.pop("error", None)
            self.teaching = data
            self.teaching_save()
            self.store.event(
                identity,
                "teaching_imported",
                {
                    "source_session": source_id,
                    "source_teaching_sha256": data["source_teaching_sha256"],
                    "recorded_count": len(data["recorded"]),
                },
            )
            return self.teaching_summary()
        reader = self.m1_readers.get(value["robot_id"]) if action == "record_point" else None
        state = reader.read() if reader else fresh_state(client, self.mode)
        point = measured_point(state, mode=self.mode, frames=value["frames"])
        if action in {"record_point", "record_start"}:
            kind = "continuous" if action == "record_start" else "points"
            with self.lock:
                if self.teaching and (self.teaching["mode"] != kind or kind == "continuous"):
                    raise ValueError("clear the existing teaching before recording a new path")
                if not self.teaching:
                    self.teaching = dict(
                        session_id=identity,
                        robot_id=value["robot_id"],
                        camera_id=value["camera_id"],
                        mode=kind,
                        status="recorded",
                        revision=0,
                        recorded=[],
                        waypoints=[],
                        frames=value["frames"],
                    )
                if kind == "points":
                    if reader:
                        validate_capture_state(state, self.mode)
                    elif max(abs(v) for v in state["velocities"]) > 0.02:
                        raise ValueError("hold still to record a discrete waypoint")
                    updated = validate_waypoints([*self.teaching["recorded"], point])
                    self.teaching["recorded"] = updated
                    self.teaching["waypoints"] = copy.deepcopy(updated)
                    self.teaching["revision"] += 1
                else:
                    self.teaching.update(status="recording", recorded=[point])
            self.teaching_save()
            if kind == "continuous":
                self.record_stop.clear()
                self.record_thread = threading.Thread(
                    target=self._record_path, args=(value, client), daemon=True
                )
                self.record_thread.start()
            return self.teaching_summary()
        if action == "sample_teaching":
            if not self.teaching:
                raise ValueError("record teaching points or a trajectory first")
            if self.teaching["status"] == "interrupted":
                raise ValueError(
                    "recording was interrupted; inspect the retained path and record again"
                )
            with self.lock:
                if "recorded_indices" in payload and (
                    "count" in payload or self.teaching["mode"] != "continuous"
                ):
                    raise ValueError(
                        "explicit indices require a continuous path and no sample count"
                    )
                points = (
                    select_path(self.teaching["recorded"], payload["recorded_indices"])
                    if "recorded_indices" in payload
                    else sample_path(self.teaching["recorded"], payload.get("count", 36))
                    if self.teaching["mode"] == "continuous"
                    else validate_waypoints(self.teaching["recorded"])
                )
                self.teaching.update(
                    waypoints=points,
                    status="sampled",
                    sampling_metric="explicit recorded indices"
                    if "recorded_indices" in payload
                    else "SE(3) arc length: 1 rad = 0.1 m",
                    revision=self.teaching["revision"] + 1,
                )
            self.teaching_save()
            return self.teaching_summary()
        if action == "plan_teaching":
            return self._plan_teaching(value, state)
        raise ValueError("unknown teaching recording operation")

    def _record_path(self, value, client):
        started = last_saved = time.monotonic()
        try:
            while not self.record_stop.wait(0.05) and not self.closed.is_set():
                if time.monotonic() - started > 600:
                    raise RuntimeError(
                        "recording reached the 10 minute limit; partial path retained"
                    )
                point = measured_point(
                    fresh_state(client, self.mode), mode=self.mode, frames=value["frames"]
                )
                with self.lock:
                    previous = self.teaching["recorded"][-1]
                    if point["timestamp"] <= previous["timestamp"]:
                        continue
                    if point["joint_names"] != previous["joint_names"]:
                        raise RuntimeError("joint identity changed while recording")
                    distance, angle = pose_distance(previous["pose"], point["pose"])
                    if distance >= 0.0005 or angle >= 0.002:
                        self.teaching["recorded"].append(point)
                        self.teaching["revision"] += 1
                if time.monotonic() - last_saved >= 1:
                    self.teaching_save()
                    last_saved = time.monotonic()
            with self.lock:
                self.teaching["status"] = "recorded"
        except Exception as exc:
            with self.lock:
                self.teaching.update(status="interrupted", error=str(exc))
        finally:
            self.teaching_save()

    def _plan_teaching(self, value, state):
        if not self.teaching or not self.teaching["waypoints"]:
            raise ValueError("select sampling points from the taught path first")
        if self.teaching["status"] == "interrupted":
            raise ValueError("teaching recording was interrupted; inspect and record a new path")
        validate_capture_state(state, self.mode)
        points = copy.deepcopy(self.teaching["waypoints"])
        if any(point["joint_names"] != state["joint_names"] for point in points):
            raise ValueError("recorded joint identity changed")
        info = self._robot(value["robot_id"]).info()
        points = observation_targets(points, info)
        # A visible, bounded envelope derived from real teaching, never global site limits.
        positions = [
            state["tcp_pose"]["position"],
            *(p["pose"]["position"] for p in self.teaching["recorded"]),
        ]
        lower = [min(p[i] for p in positions) - 0.02 for i in range(3)]
        upper = [max(p[i] for p in positions) + 0.02 for i in range(3)]
        envelope = dict(workspace_min=lower, workspace_max=upper)
        if any(any(p["limit_adjustment_rad"]) for p in points):
            code, model, _ = self.get(f"/calibration-assets/robot/{value['robot_id']}/model.urdf")
            if code != 200:
                raise ValueError(
                    "a matching robot model is required to review adjusted sampling paths"
                )
            envelope = observation_envelope(
                model, info, value["frames"], state, points, self.teaching["recorded"]
            )
        plan = dict(
            source_session=value["id"],
            revision=self.teaching["revision"],
            frames=value["frames"],
            start=state["tcp_pose"],
            start_joints=state["positions"],
            waypoints=points,
            sampling_policy={
                "kind": "stationary_observation",
                "joint_limit_margin_rad": 0.1,
                "joint_goal_tolerance_rad": 0.08,
                "pose_source": "measured joints at stationary image acquisition",
                "adjusted_points": sum(any(p["limit_adjustment_rad"]) for p in points),
                "joint_limits": info["joint_limits"],
            },
            **envelope,
            created_unix=time.time(),
            path_scope="robot joint-space motion between taught points; displayed TCP trace is the measured demonstration",
        )
        self.teaching_plan = plan
        return copy.deepcopy(plan)

    def _run_teaching(self, key, confirmed, solve):
        value = self.store.read(self.active_session)
        control = self.controls[value["robot_id"]]
        control.check(key, enabled=False)
        try:
            return self._execute_teaching(key, confirmed, solve)
        finally:
            control.stop()
            if control.snapshot()["fault"]:
                raise RuntimeError(control.snapshot()["fault"])

    def _execute_teaching(self, key, confirmed, solve):
        if confirmed is not True or self.teaching_plan is None:
            raise ValueError("review the selected sampling points and confirm the execution path")
        plan = copy.deepcopy(self.teaching_plan)
        if (
            time.time() - plan["created_unix"] > 120
            or plan["revision"] != self.teaching["revision"]
        ):
            raise ValueError("teaching plan expired or changed; regenerate it")
        value = self.store.read(plan["source_session"])
        control = self.controls[value["robot_id"]]
        state = control.check(key, idle=True)
        if plan.get("model_sha256"):
            code, model, _ = self.get(f"/calibration-assets/robot/{value['robot_id']}/model.urdf")
            if code != 200 or hashlib.sha256(model).hexdigest() != plan["model_sha256"]:
                raise ValueError("robot model changed; regenerate the sampling plan")
        if control.info["joint_limits"] != plan["sampling_policy"]["joint_limits"]:
            raise ValueError("robot joint limits changed; regenerate the plan")
        if (
            state["frames"] != plan["frames"]
            or max(abs(a - b) for a, b in zip(state["positions"], plan["start_joints"])) > 0.02
        ):
            raise ValueError("robot starting pose or coordinates changed; regenerate the plan")
        points = plan["waypoints"]
        if solve:
            self._validate_teaching_solve(points)
        self.teaching_plan = None
        target = self._teaching_target(value)
        with self.lock:
            self.active_session = target["id"]
            self.teaching = copy.deepcopy(self.teaching)
            self.teaching.update(
                session_id=target["id"], source_session=value["id"], status="executing"
            )
            self.teaching.pop("error", None)
            self.job.update(total=len(points), target_session=target["id"], phase="moving")
        self.teaching_save()
        self.store.event(target["id"], "automatic_capture_started", plan)
        capture_completed = False
        try:
            for index, point in enumerate(points):
                if self.cancel.is_set():
                    raise RuntimeError("automatic capture cancelled")
                self.job.update(phase="moving", point_id=point["id"])
                motion = control.execute(key, "move_joints", point)
                self.store.event(
                    target["id"], "waypoint_motion", dict(point=point["id"], motion=motion)
                )
                self._await_teaching_motion(control, key, motion, plan)
                self.job["phase"] = "holding"
                holding = self._hold_teaching_point(control, key, plan)
                self.store.event(
                    target["id"], "observation_hold", dict(point=point["id"], motion=holding)
                )
                self._await_teaching_motion(control, key, holding, plan)
                sample = self._capture_teaching_point(
                    control,
                    key,
                    target["id"],
                    point["split"],
                    plan=plan,
                    source={
                        "session": value["id"],
                        "capture_policy": "retain_unobserved",
                        "teaching_point": point["id"],
                        "recorded_timestamp": point["timestamp"],
                        "target_joints": point["positions"],
                        "observation_hold": holding,
                        "recorded_joints": point["recorded_positions"],
                        "joint_goal_tolerances": point["joint_goal_tolerances"],
                        "limit_adjustment_rad": point["limit_adjustment_rad"],
                    },
                )
                self.store.event(
                    target["id"],
                    "waypoint_captured",
                    dict(
                        point=point["id"],
                        sample=sample["id"],
                        motion=motion["id"],
                        calibration_usable=sample.get("calibration_usable", True),
                        rejection_reason=sample.get("rejection_reason"),
                    ),
                )
                self.job["progress"] = index + 1
            control.stop()
            if control.snapshot()["fault"]:
                raise RuntimeError(control.snapshot()["fault"])
            self.teaching["status"] = "captured"
            self.teaching_save()
            capture_completed = True
            result = dict(session=target["id"], captured=len(points))
            if solve:
                self.job["phase"] = "solving"
                result["solution"] = self._solve_job(target["id"])
            self.store.event(target["id"], "automatic_capture_completed", result)
            self.job["phase"] = "completed"
            return result
        except Exception as exc:
            self.teaching.update(
                status="captured" if capture_completed else "capture_failed", error=str(exc)
            )
            self.teaching_save()
            self.store.event(
                target["id"],
                "automatic_calibration_failed" if capture_completed else "automatic_capture_failed",
                {"error": str(exc), "completed": self.job["progress"]},
            )
            raise

    def _hold_teaching_point(self, control, key, plan):
        from robot_application_toolkit.console_control import ObservationNotSettled

        deadline = time.monotonic() + 8
        while True:
            measured = control.check(key, idle=True)
            if self.cancel.is_set() or time.monotonic() >= deadline:
                raise RuntimeError("robot did not settle before the observation hold")
            if any(
                not lo <= p <= hi
                for p, lo, hi in zip(
                    measured["tcp_pose"]["position"], plan["workspace_min"], plan["workspace_max"]
                )
            ):
                raise RuntimeError("measured TCP left the taught workspace envelope")
            try:
                return control.execute(key, "hold_observation", {})
            except ObservationNotSettled:
                # This typed rejection guarantees that no command was submitted.
                # Other failures (including unknown RPC results) are never retried.
                self.cancel.wait(0.02)

    def _await_teaching_motion(self, control, key, motion, plan):
        deadline = time.monotonic() + motion.get("duration", 30) + 15
        while True:
            measured = control.check(key)
            if self.cancel.is_set() or time.monotonic() > deadline:
                raise RuntimeError("automatic capture cancelled or robot motion timed out")
            if any(
                not lo <= p <= hi
                for p, lo, hi in zip(
                    measured["tcp_pose"]["position"],
                    plan["workspace_min"],
                    plan["workspace_max"],
                )
            ):
                raise RuntimeError("measured TCP left the taught workspace envelope")
            result = control.client.motion(motion["id"])
            if result["status"] in {"succeeded", "cancelled", "aborted", "failed"}:
                if result["status"] != "succeeded":
                    raise RuntimeError("robot did not reach sampling point: " + str(result))
                # The action result can arrive before the idle state topic.
                # Wait for both before the next hold/capture transaction.
                if measured["mode"] == "idle":
                    break
            self.cancel.wait(0.05)

    def _capture_teaching_point(self, control, key, identity, split, source, *, plan):
        source = copy.deepcopy(source)
        for attempt in range(3):
            try:
                return self._settled_teaching_capture(control, key, identity, split, source)
            except RobotNotStationary as exc:
                if attempt == 2 or self.cancel.is_set():
                    raise
                # The previous hold is terminal, but an impedance arm can drift
                # against it. Establish a new measured hold instead of accepting
                # a moving image or pursuing the original taught position.
                self.job["phase"] = "holding"
                holding = self._hold_teaching_point(control, key, plan)
                self.store.event(
                    identity,
                    "observation_recenter",
                    dict(point=source["teaching_point"], reason=str(exc), motion=holding),
                )
                source.setdefault("observation_recenters", []).append(holding)
                self._await_teaching_motion(control, key, holding, plan)

    def _settled_teaching_capture(self, control, key, identity, split, source):
        deadline = time.monotonic() + 15
        while True:
            self.job["phase"] = "settling"
            self._wait_teaching_stationary(
                control, key, timeout_s=max(0, deadline - time.monotonic())
            )
            self.job["phase"] = "capturing"
            try:
                return self._capture(identity, split, source=source)
            except RobotNotStationary as exc:
                # Only discard a not-yet-committed observation. Never retry a motion,
                # a changed control owner, a fault, camera identity, or a disk failure.
                self.store.event(
                    identity,
                    "sampling_wait",
                    {"point": source["teaching_point"], "reason": str(exc)},
                )
                if self.cancel.is_set() or time.monotonic() >= deadline:
                    raise

    def _wait_teaching_stationary(self, control, key, *, timeout_s=8):
        deadline, stable_since, previous = time.monotonic() + timeout_s, None, None
        while time.monotonic() < deadline:
            if self.cancel.wait(0.05):
                raise RuntimeError("automatic capture cancelled")
            current = control.check(key, idle=True)
            try:
                validate_capture_state(current, self.mode)
            except RobotNotStationary:
                stable_since, previous = None, None
                continue
            if previous:
                distance, angle = pose_distance(previous["tcp_pose"], current["tcp_pose"])
                if distance > 0.0002 or angle > 0.002:
                    stable_since = None
            if stable_since is None:
                stable_since, previous = time.monotonic(), current
            if time.monotonic() - stable_since >= 0.7:
                return
        raise RobotNotStationary("robot did not become stationary at the sampling point")
