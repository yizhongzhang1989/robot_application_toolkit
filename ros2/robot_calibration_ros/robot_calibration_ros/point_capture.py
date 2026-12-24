"""Reviewed camera runs for explicitly bound, shared-command M1 controllers."""

import copy
import hashlib
import json
import math
import threading
import time
import uuid
from pathlib import Path

from robot_application_toolkit.console_control import fresh_state
from robot_calibration.capture import atomic_json, safe_child
from robot_calibration.sessions import RobotNotStationary, validate_capture_state


def identity(state):
    return [
        state["instance_id"],
        state["feedback_generation"],
        state["takeover_generation"],
        state["settings_revision"],
        state["frames"],
        state["joint_names"],
    ]


def require_idle(state, *, released):
    """Check M1 availability; released=None observes either shared drive state.

    True still proves a completed release, and False requires an armed drive.
    The manager's armed/claimed flags are not ownership by a particular client.
    """
    from dobot_control.wide import setup_issue

    if released is not None and type(released) is not bool:
        raise ValueError("released must be True, False or None")
    graph = state["ros2_control"]
    if (
        state["backend"] != "hardware"
        or state.get("read_only") is not False
        or not state["connected"]
        or state["errors"]
        or not state["enabled"]
        or state["mode"] != "idle"
        or state["device_mode"] != "idle"
        or not 0 <= state["feedback_age"] < 0.12
        or any(
            state.get(k)
            for k in (
                "motion",
                "streaming",
                "running",
                "drag",
                "jog",
                "paused",
                "feedback_frozen",
                "stop_unconfirmed",
                "recovery_required",
                "outside_workcell",
                "rearm_outside_anchor",
                "outside_command_limits",
                "controller_alarm",
            )
        )
        or graph["stopping"]
        or (released is True and (graph["armed"] or graph["claimed"]))
        or (released is False and (not state["command_ready"] or not graph["armed"]))
        or (released is None and graph["armed"] and not state["command_ready"])
        or state["frames"]["tcp"]["active"] != "flange"
    ):
        raise RuntimeError("请确认原控制器已上电、空闲、法兰工具有效，已退出拖动且无其他操作")
    if issue := setup_issue(state):
        raise RuntimeError(issue)


class PointCapture:
    """One reviewed run. The controller owns physical motion; this class never queues goals."""

    def __init__(self, camera, bindings, root):
        self.camera = camera
        self.bindings = bindings
        self.marker = Path(root) / camera.mode / "point-interrupted.json"
        self.guard = threading.RLock()
        self.plan = self.active = None
        self.finished = None
        self.stop_epoch = 0
        self.fault = "上次采集中断，请核对现场和原控制器" if self.marker.exists() else None

    def available(self, robot_id):
        robot = self.camera.catalog().get(robot_id, {})
        endpoint = self.bindings.get(robot_id)
        return bool(
            endpoint
            and self.camera.mode == "hardware"
            and robot.get("kind") == "robot"
            and robot.get("mode") == "hardware"
            and robot.get("topics", {}).get("state", {}).get("name") == endpoint + "/state"
            and self.camera.information.get(robot_id, {}).get("kinematics") == "m1pro_scara"
        )

    def annotate(self, data):
        for robot in data["robots"]:
            key = robot["id"]
            if self.available(key):
                robot["point_capture"] = dict(
                    fault=self.fault, active=bool(self.active and self.active.robot_id == key)
                )
        return data

    def _selection(self, body):
        c = self.camera
        c._idle()
        if c.record_thread and c.record_thread.is_alive():
            raise ValueError("请先结束示教录制")
        if any(v.snapshot()["active"] or v.snapshot()["stopping"] for v in c.controls.values()):
            raise ValueError("请先退出其他示教控制")
        if self.active or self.fault:
            raise ValueError(self.fault or "自动任务尚未结束")
        session = c.store.read(c.active_session)
        t = c.teaching
        if (
            not t
            or t["status"] not in {"recorded", "sampled", "captured", "capture_failed"}
            or not t["waypoints"]
            or t["frames"] != session["frames"]
            or session["calibration_mode"] == "intrinsic"
            or not self.available(session["robot_id"])
            or any(
                body.get(k) != value or t[k] != value
                for k, value in (
                    ("session_id", session["id"]),
                    ("robot_id", session["robot_id"]),
                    ("camera_id", session["camera_id"]),
                )
            )
        ):
            raise ValueError("请核对当前手眼会话、点位、相机和机器人连接")
        camera = c.catalog().get(session["camera_id"])
        if not camera or (camera["instance_id"], camera["topics"]) != c.camera_identity:
            raise ValueError("相机来源已变化，请重新打开会话")
        c.source.read(timeout_s=1, max_age_s=0.25)
        return session

    def _connect(self, key):
        from dobot_control.client import M1RosClient

        if not self.available(key):
            raise ValueError("未绑定此机器人的点位控制服务")
        return M1RosClient(namespace=self.bindings[key], timeout=3)

    def _stationary(self, key):
        # Starting or closing a DDS client can interrupt packet cadence. Wait
        # for a complete new native window, never reuse an earlier decision.
        deadline = time.monotonic() + 2
        while True:
            state = self.camera.m1_readers[key].read()
            try:
                validate_capture_state(state, self.camera.mode)
                return state
            except RobotNotStationary:
                if time.monotonic() >= deadline or self.camera.closed.wait(0.025):
                    raise

    def _remaining(self, session):
        """Only extend a verified prefix. Never infer an unsent move from a missing image."""
        from dobot_control import model

        teaching = self.camera.teaching
        points, samples = teaching["waypoints"], session["samples"]
        events = session["events"]
        starts = [e["details"] for e in events if e["kind"] == "automatic_capture_started"]
        submissions = [e["details"] for e in events if e["kind"] == "point_submission"]
        captures = [e["details"] for e in events if e["kind"] == "waypoint_captured"]
        if (
            teaching["status"] != "capture_failed"
            or not 0 < len(samples) < len(points)
            or len(starts) != 1
            or starts[0]["waypoints"] != points
            or starts[0]["source_session"] != teaching["source_session"]
            or len(captures) != len(samples)
        ):
            raise ValueError("记录不完整或示教点已变更，无法补采")
        directory = self.camera.store.directory(session["id"])
        completed = []
        for point, sample, event in zip(points[: len(samples)], samples, captures, strict=True):
            src = sample.get("source") or {}
            if (
                src.get("teaching_point") != point["id"]
                or event["point"] != point["id"]
                or src.get("target_joints") != point["positions"]
                or event["sample"] != sample["id"]
                or event["motion"] != src.get("motion_id")
                or not model.near(sample["after"]["positions"], point["positions"])
                or sample["after"]["frames"] != session["frames"]
                or hashlib.sha256(safe_child(directory, sample["image"]).read_bytes()).hexdigest()
                != sample["image_sha256"]
            ):
                raise ValueError("已采图像、位姿或动作回执与示教点不一致")
            if event["motion"]:
                completed.append((point["id"], event["motion"], "accepted"))
        arrived = None
        if len(submissions) == len(completed) + 1:
            # The controller may have finished and released the axes before the
            # image was committed. Only a matching terminal receipt permits a photo.
            point = points[len(samples)]
            sent = submissions[-1]
            receipts = [
                e["details"]["motion"]
                for e in events
                if e["kind"] == "waypoint_motion" and e["details"]["point"] == point["id"]
            ]
            if len(receipts) != 1:
                raise ValueError("缺少唯一的到位回执，不能重发或补拍")
            receipt = receipts[0]
            task = receipt.get("motion") or {}
            if (
                not sent.get("motion_id")
                or receipt.get("motion_id") != sent["motion_id"]
                or receipt.get("request_id") != sent["request_id"]
                or task.get("id") != sent["motion_id"]
                or not all(
                    status == "succeeded"
                    for status in (
                        receipt.get("status"),
                        task.get("status"),
                        task.get("firmware_status"),
                        task.get("jtc_status"),
                    )
                )
                or not model.near(task["positions"], point["positions"])
            ):
                raise ValueError("原动作没有确认到位，不能重发或补拍")
            arrived = sent["motion_id"]
            completed.append((point["id"], arrived, "accepted"))
        if completed != [(m["point"], m["motion_id"], m["status"]) for m in submissions]:
            raise ValueError("存在未配对的运动提交，不允许补发")
        return starts[0], len(samples), arrived

    def preview(self, body):
        from dobot_control import model

        c = self.camera
        with self.guard:
            epoch = self.stop_epoch
            self.plan = None
        session = self._selection(body)
        key = session["robot_id"]
        points = copy.deepcopy(c.teaching["waypoints"])
        previous, offset, arrived = None, 0, None
        if body.get("remaining_only") is True:
            previous, offset, arrived = self._remaining(session)
            points = points[offset:]
        with self._connect(key) as client:
            info = client.info()
            observed = self._stationary(key)
            state = client.query_state()
            require_idle(state, released=True)
            if previous and (
                previous["identity"] != identity(state)
                or previous["server"] != client.server_instance
                or previous["camera_instance"] != c.camera_identity[0]
                or previous["device_instance"] != c.catalog()[key]["instance_id"]
                or not model.near(
                    state["positions"],
                    points[0]["positions"]
                    if arrived
                    else session["samples"][-1]["after"]["positions"],
                )
                or (
                    arrived
                    and (
                        (state.get("last_motion") or {}).get("id") != arrived
                        or state["last_motion"]["status"] != "succeeded"
                    )
                )
            ):
                raise ValueError("控制器、相机、工具或补采起点已变化，请重新核对")
            if (
                info.get("kinematics") != "m1pro_scara"
                or info.get("instance_id") != state["instance_id"]
                or identity(state) != identity(observed)
                or state["command_generation"] != observed["command_generation"]
                or state["frames"] != session["frames"]
                or not {"shared_commands", "point_motion", "enable", "stop"}
                <= set(info["capabilities"])
                or any(p["joint_names"] != state["joint_names"] for p in points)
            ):
                raise ValueError("点位控制服务与当前机器人、坐标或能力不匹配")
            path = client.preview_joint_path([p["positions"] for p in points])
            if (
                path["instance_id"] != state["instance_id"]
                or not model.near(path["start"], state["positions"])
                or any(s["near_singularity"] for s in path["segments"])
            ):
                raise ValueError("起点变化或路径接近奇异位形，请重新示教")
            xyz = [model.fk(q)["position"] for q in path["samples"]]
            for p, segment in zip(points, path["segments"], strict=True):
                if math.dist(p["pose"]["position"], xyz[segment["end_sample"]]) > 0.001:
                    raise ValueError("示教位姿与控制器正解不符，请核对工具和模型")
            plan = dict(
                id=uuid.uuid4().hex,
                source_session=session["id"],
                robot_id=key,
                camera_id=session["camera_id"],
                camera_instance=c.camera_identity[0],
                device_instance=c.catalog()[key]["instance_id"],
                revision=c.teaching["revision"],
                created_unix=time.time(),
                waypoints=points,
                completed_prefix=offset,
                arrived_motion=arrived,
                start_joints=state["positions"],
                identity=identity(state),
                generation=state["command_generation"],
                server=client.server_instance,
                workspace_min=list(map(min, zip(*xyz))),
                workspace_max=list(map(max, zip(*xyz))),
                path=xyz,
                speed_j=5,
                acc_j=3,
                collision_checked=False,
            )
        with self.guard:
            if self.stop_epoch != epoch:
                raise RuntimeError("预览期间收到停止，计划已失效")
            self.plan = plan
        return {k: v for k, v in plan.items() if k not in {"identity", "server"}}

    def start(self, body):
        session = self._selection(body)
        c = self.camera
        plan = self.plan
        key = body.get("session_key")
        if (
            not plan
            or body.get("plan_id") != plan["id"]
            or body.get("setup_confirmed") is not True
            or body.get("interlock_confirmed") is not True
            or not isinstance(key, str)
            or len(key) != 36
            or plan["source_session"] != session["id"]
            or plan["waypoints"] != c.teaching["waypoints"][plan["completed_prefix"] :]
            or (
                plan["completed_prefix"]
                and self._remaining(session)[1:]
                != (plan["completed_prefix"], plan["arrived_motion"])
            )
            or plan["revision"] != c.teaching["revision"]
            or not 0 <= time.time() - plan["created_unix"] <= 120
            or type(body.get("solve")) is not bool
        ):
            raise ValueError("请重新生成计划并核对现场、路径和控制权")
        run = PointRun(self, plan, key)
        with self.guard:
            if self.plan is not plan:
                raise ValueError("计划已取消或被使用")
            self.plan = None
            self.active = run
            try:
                return c._submit("automatic", lambda: run.execute(session, body["solve"]))
            except Exception:
                self.active = None
                raise

    def heartbeat(self, body):
        with self.guard:
            run = self.active
            pair = body.get("robot_id"), body.get("session_key")
            if run and pair == (run.robot_id, run.key):
                run.beat = time.monotonic()
                run.connected.set()
                return True
            return pair == self.finished  # Late heartbeat while the UI receives the terminal job.

    def stop(self):
        with self.guard:
            self.stop_epoch += 1
            self.plan = None
            run = self.active
            if run:
                self.camera.cancel.set()
        if run:
            run.halt()
        return bool(run)

    def recover(self, body):
        self.camera._idle()
        if not self.fault or self.active or body.get("confirmed") is not True:
            raise ValueError("请先核对现场，确认任务已经停止")
        key = json.loads(self.marker.read_text())["robot_id"]
        if body.get("robot_id") != key:
            raise ValueError("请先选择中断的机器人")
        with self._connect(key) as client:
            client.info()
            observed = self._stationary(key)
            state = client.query_state()
            require_idle(state, released=True)
            if (
                identity(observed) != identity(state)
                or observed["command_generation"] != state["command_generation"]
            ):
                raise ValueError("机器人反馈与控制器不一致")
        self.marker.unlink()
        self.fault = self.plan = None
        return dict(motion_resumed=False)


class PointRun:
    def __init__(self, owner, plan, key):
        self.owner, self.c = owner, owner.camera
        self.plan, self.key = plan, key
        self.robot_id = plan["robot_id"]
        self.generation = plan["generation"]
        self.origin = plan["start_joints"]
        self.client = None
        self.beat = time.monotonic()
        self.connected = threading.Event()
        self.done = threading.Event()
        self.stop_lock = threading.Lock()
        self.live_command = False
        self.stop_error = self.interruption = None

    def check(self):
        if self.c.cancel.is_set() or self.c.closed.is_set() or time.monotonic() - self.beat > 2:
            raise RuntimeError(self.interruption or "采集已停止或页面心跳已失效")
        devices = self.c.catalog()
        if (
            devices.get(self.robot_id, {}).get("instance_id") != self.plan["device_instance"]
            or devices.get(self.plan["camera_id"], {}).get("instance_id")
            != self.plan["camera_instance"]
        ):
            raise RuntimeError("机器人或相机离线或已更换")

    def watch(self):
        while not self.done.wait(0.05):
            try:
                self.check()
                # The controller holds its state publisher lock while releasing JTC.
                # That interval is covered by the stop receipt, not an old running packet.
                if not self.live_command or self.stop_lock.locked():
                    continue
                state = fresh_state(self.client, "hardware")
                if identity(state) != self.plan["identity"] or state.get("feedback_frozen"):
                    raise RuntimeError("机器人连接、接管代次或坐标已变化")
                if any(
                    not lo - 0.02 <= v <= hi + 0.02
                    for lo, v, hi in zip(
                        self.plan["workspace_min"],
                        state["tcp_pose"]["position"],
                        self.plan["workspace_max"],
                        strict=True,
                    )
                ):
                    raise RuntimeError("实测 TCP 已离开预览范围，停止采集")
            except Exception as exc:
                self.interruption = str(exc)
                self.c.cancel.set()
                self.halt()
                return

    def halt(self):
        # A separate ROS transaction can preempt a blocked point submission/wait.
        with self.stop_lock:
            if self.live_command:
                self.live_command = False
                try:
                    with self.client.scoped() as stop:
                        stop.server_instance = self.plan["server"]
                        try:
                            state = stop.state()
                        except RuntimeError:
                            # An enable/hold transaction may temporarily stall the topic.
                            # Read the pinned controller directly before issuing any stop.
                            state = stop.query_state()
                        if identity(state)[:3] != self.plan["identity"][:3]:
                            raise RuntimeError("连接或物理控制权已变化，请现场确认停止")
                        if state.get("stop_unconfirmed") or state.get("recovery_required"):
                            raise RuntimeError("控制器要求人工复核停止")
                        result = stop.stop()
                        require_idle(result, released=True)
                        if identity(result) != self.plan["identity"]:
                            raise RuntimeError("停止时反馈身份已改变")
                        self.generation += 1
                        if (
                            not self.c.cancel.is_set()
                            and result["command_generation"] != self.generation
                        ):
                            raise RuntimeError("停止期间有其他控制指令，请核对现场")
                except Exception as exc:
                    self.stop_error = "停止未确认：" + str(exc)
            if self.stop_error:
                self.interruption = self.stop_error
                self.c.cancel.set()

    def verify(self, state, target, *, released):
        from dobot_control import model

        self.check()
        require_idle(state, released=released)
        if identity(state) != self.plan["identity"]:
            raise RuntimeError("控制器、工具或反馈身份变化，已停止后续采集")
        if state["command_generation"] != self.generation:
            raise RuntimeError(
                f"指令代次已变化：预期 {self.generation}，实际 {state['command_generation']}"
            )
        if not model.near(state["positions"], target):
            raise RuntimeError(f"实测关节与本段起点或终点不符：{state['positions']} / {target}")

    def settle(self, target):
        deadline = time.monotonic() + 3
        while True:
            self.check()
            entry = self.c.feedback.get(self.robot_id)
            if entry and entry[1]["command_generation"] >= self.generation:
                state = self.c.m1_readers[self.robot_id].read()
                try:
                    validate_capture_state(state, self.c.mode)
                    self.verify(state, target, released=True)
                    return state
                except RobotNotStationary:
                    pass
            if time.monotonic() >= deadline:
                raise RuntimeError("未收到释放控制后的连续停稳反馈")
            self.c.cancel.wait(0.025)

    def move(self, point):
        from dobot_control import model
        from dobot_control.point import identity as point_identity

        q = point["positions"]
        state = self.client.query_state()
        self.verify(state, self.origin, released=True)
        if model.near(state["positions"], q):
            return {"status": "already_at_target"}
        # One explicit run confirmation covers exactly the displayed endpoints.
        # A replacement, power loss or external stop invalidates the whole run.
        self.c.source.read(timeout_s=1, max_age_s=0.25)
        with self.stop_lock:
            self.verify(self.client.query_state(), self.origin, released=True)
            self.check()
            self.live_command = True
            state = self.client.enable()
            self.generation += 1
            self.verify(state, self.origin, released=False)
            # Enable holds the controller's publisher lock. No motion until the
            # subscription has caught up to this exact admission generation.
            deadline = time.monotonic() + 1
            while True:
                self.check()
                try:
                    packet = self.client.state()
                except RuntimeError:
                    packet = None
                if packet and packet["command_generation"] >= self.generation:
                    self.verify(packet, self.origin, released=False)
                    break
                if time.monotonic() >= deadline:
                    raise RuntimeError("使能后未收到对应的新鲜反馈，未发送运动目标")
                self.c.cancel.wait(0.015)
        preview = self.client.preview_point(
            positions=q, speed_j=self.plan["speed_j"], acc_j=self.plan["acc_j"]
        )
        if (
            preview["interpolation"] != "JointMovJ"
            or preview["identity"] != list(point_identity(state))
            or not model.near(preview["start"], self.origin)
            or not model.near(preview["positions"], q, model.HOLD_NOISE)
            or preview["speed_j"] != self.plan["speed_j"]
            or preview["acc_j"] != self.plan["acc_j"]
        ):
            raise RuntimeError("控制器预检与审核的起点、终点或倍率不一致")
        self.check()
        receipt = self.client.submit_point(preview)
        self.c.store.event(
            self.c.active_session,
            "point_submission",
            {
                "point": point["id"],
                "request_id": receipt.get("request_id"),
                "motion_id": receipt.get("motion_id"),
                "status": receipt["status"],
            },
        )
        if receipt["status"] != "accepted":
            raise RuntimeError("点位指令未确认，不重发：" + receipt["error"])
        result = self.client.wait_result(receipt, timeout=35)
        if (
            result["status"] != "succeeded"
            or result.get("motion_id") != receipt["motion_id"]
            or not model.near(result["motion"]["positions"], q)
        ):
            raise RuntimeError(f"点位运动未完成：{result['status']} {result.get('error', '')}")
        self.generation += 2  # admission and terminal state
        self.verify(self.client.query_state(), q, released=False)
        self.halt()
        self.check()
        return result

    def collect(self, session):
        c = self.c
        self.settle(self.origin)
        self.verify(self.client.query_state(), self.origin, released=True)
        offset = self.plan["completed_prefix"]
        target = session if offset else c._teaching_target(session)
        sid = target["id"]
        origin = c.teaching["source_session"] if offset else session["id"]
        with c.lock:
            c.active_session = sid
            c.teaching = copy.deepcopy(c.teaching)
            c.teaching.update(session_id=sid, source_session=origin, status="executing")
            c.teaching.pop("error", None)
            c.job.update(
                total=len(self.plan["waypoints"]) + offset,
                progress=offset,
                target_session=sid,
                phase="moving",
            )
        c.teaching_save()
        c.store.event(
            sid, "remaining_capture_started" if offset else "automatic_capture_started", self.plan
        )
        for index, point in enumerate(self.plan["waypoints"], offset):
            if index == offset and self.plan["arrived_motion"]:
                # Photo only. This branch cannot fall through to a point submission.
                state = self.client.query_state()
                self.verify(state, point["positions"], released=True)
                last = state.get("last_motion") or {}
                if (
                    last.get("id") != self.plan["arrived_motion"]
                    or last.get("status") != "succeeded"
                ):
                    raise RuntimeError("原到位动作已改变，拒绝补拍")
                motion = dict(motion_id=last["id"])
                c.store.event(sid, "stationary_recheck", dict(point=point["id"], motion=last["id"]))
            else:
                c.job.update(point_id=point["id"], phase="moving")
                motion = self.move(point)
                c.store.event(sid, "waypoint_motion", dict(point=point["id"], motion=motion))
            self.origin = point["positions"]
            c.job.update(point_id=point["id"], phase="settling")
            sample = self.capture_stationary(
                sid,
                point["split"],
                verify_feedback=self.verify_capture,
                source=dict(
                    session=origin,
                    teaching_point=point["id"],
                    target_joints=self.origin,
                    motion_id=motion.get("motion_id"),
                    recorded_timestamp=point["timestamp"],
                    capture_policy="retain_unobserved",
                ),
            )
            c.store.event(
                sid,
                "waypoint_captured",
                dict(
                    point=point["id"],
                    sample=sample["id"],
                    motion=motion.get("motion_id"),
                    calibration_usable=sample["calibration_usable"],
                ),
            )
            c.job["progress"] = index + 1
        self.verify(self.client.query_state(), self.origin, released=True)
        return dict(session=sid, captured=c.job["progress"])

    def capture_stationary(self, sid, split, *, verify_feedback, source):
        """Discard only uncommitted frame pairs. No motion or write is replayed."""
        deadline = time.monotonic() + 8
        while True:
            self.c.job["phase"] = "settling"
            self.settle(self.origin)
            self.c.job["phase"] = "capturing"
            try:
                return self.c._capture(sid, split, verify_feedback=verify_feedback, source=source)
            except RobotNotStationary as exc:
                if time.monotonic() >= deadline:
                    raise
                self.verify(self.client.query_state(), self.origin, released=True)
                self.c.store.event(
                    sid, "sampling_wait", dict(point=source["teaching_point"], reason=str(exc))
                )

    def verify_capture(self, state):
        self.verify(state, self.origin, released=True)

    def execute(self, session, solve):
        c = self.c
        watcher = None
        result = None
        try:
            self.owner.marker.parent.mkdir(exist_ok=True, parents=True)
            atomic_json(self.owner.marker, dict(robot_id=self.robot_id, plan=self.plan["id"]))
            while not self.connected.wait(0.05):
                self.check()
            with self.owner._connect(self.robot_id) as client:
                self.client = client
                client.server_instance = self.plan["server"]
                client.info()
                # Wait for the command client's own state stream before any writes.
                fresh_state(client, c.mode)
                watcher = threading.Thread(target=self.watch, daemon=True)
                watcher.start()
                try:
                    result = self.collect(session)
                finally:
                    self.done.set()
                    self.halt()
                    watcher.join()
            self.check()
            c.teaching["status"] = "captured"
            c.teaching_save()
            c.store.event(result["session"], "automatic_capture_completed", result)
            self.owner.marker.unlink()
        except Exception as exc:
            error = self.stop_error or self.interruption or str(exc)
            self.owner.fault = error
            if c.active_session != session["id"] or self.plan["completed_prefix"]:
                c.teaching.update(status="capture_failed", error=error)
                c.teaching_save()
                c.store.event(
                    c.active_session,
                    "automatic_capture_failed",
                    dict(error=error, completed=c.job["progress"]),
                )
            raise RuntimeError(error) from exc
        finally:
            with self.owner.guard:
                self.owner.finished = self.robot_id, self.key
                self.owner.active = None
        if solve:
            c.job["phase"] = "solving"
            try:
                result["solution"] = c._solve_job(result["session"])
            except Exception as exc:
                c.teaching["error"] = str(exc)
                c.teaching_save()
                raise
        c.job["phase"] = "completed"
        return result
