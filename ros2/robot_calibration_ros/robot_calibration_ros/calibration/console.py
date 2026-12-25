"""Reusable calibration controller; ROS devices join dynamically, startup is passive."""

import base64
import copy
import hashlib
import json
import mimetypes
import os
import re
import subprocess
import sys
import threading
import time
import uuid
from importlib.resources import files
from pathlib import Path
from urllib.parse import unquote

from robot_calibration.sessions import (
    CalibrationSessions,
    calibration_readiness,
    safe_child,
    validate_capture_state,
)
from robot_runtime_common.ros_devices import DeviceSubscriber

from .descriptions import RobotDescriptions
from .observation import PoseHistory, board_observation
from .scara import M1FeedbackReader, intrinsic_candidates, is_m1, observation_descriptor
from .teaching import TeachingWorkflow


class CalibrationConsole(TeachingWorkflow):
    detection_enabled = True
    observation_topic = "calibration/observation"

    def __init__(
        self,
        *,
        node,
        station_id,
        mode,
        toolkit_root,
        data_dir,
        pattern=None,
        assets=None,
        asset_resolver=None,
    ):
        self.node, self.mode, self.station_id = node, mode, station_id
        self.toolkit = Path(toolkit_root).expanduser().resolve() if toolkit_root else None
        self.data_dir = Path(data_dir).expanduser().resolve()
        self.default_pattern = pattern or {
            "pattern_id": "standard_chessboard",
            "parameters": {"width": 8, "height": 6, "square_size": 0.02},
        }
        self.asset_resolver = asset_resolver
        self.lock = threading.RLock()
        self.post_lock = threading.Lock()
        self.closed = threading.Event()
        self.cancel = threading.Event()
        self.thread = None
        self.image_thread = self.detection_thread = None
        self.image = None
        self.worker = None
        self.devices = None
        self.descriptions = None
        self.store = None
        self.intrinsic_stores = {}
        self.clients, self.controls, self.information = {}, {}, {}
        self.m1_readers = {}
        self.robot_instances = {}
        self.feedback, self.failures = {}, {}
        self.pose_history = PoseHistory()
        self.active_session = None
        self.active_camera_id = None
        self.camera_previews = {}
        self.preview_lock = threading.RLock()
        self.source = None
        self.workflow = None
        self.board = None
        self.display_observation = None
        self.overlay = None
        self.job = None
        self.preview = None
        self.requests = {}
        self.assets = dict(assets or {})
        self.camera_identity = None
        self.teleop = None
        self.teleop_thread = None
        self.teleop_subscription = None
        self.observation_publisher = None
        self.teaching = self.teaching_plan = self.record_thread = None
        self.record_stop = threading.Event()

    def _prepare(self):
        """Load the vision stack without threads, subscriptions or command endpoints."""
        with self.lock:
            if self.store is not None:
                return
            from robot_calibration import CameraCalibration

            # Validate the supplied toolkit and board before opening services.
            self.default_pattern = CameraCalibration(
                self.toolkit, self.default_pattern
            ).pattern_config
            self.store = CalibrationSessions(self.data_dir, self.toolkit, self.mode)
            self.intrinsic_stores["camera"] = self.store

    def _start(self):
        # Heartbeats and stop requests must not queue behind dashboard/session IO.
        if self.thread is not None:
            return
        with self.lock:
            if self.thread is not None:
                return
            self._prepare()
            # Robot clients and the selected image source own their data streams.
            # The console needs discovery only, not a second subscription to every camera.
            self.devices = DeviceSubscriber(
                self.node, self.station_id, self.mode, subscribe_data=False
            )
            self.descriptions = RobotDescriptions(self.node, self.catalog, self._display_assets)
            from std_msgs.msg import String

            self.observation_publisher = self.node.create_publisher(
                String, f"/{self.station_id}/{self.observation_topic}", 1
            )
            self.thread = threading.Thread(target=self._observe, daemon=True)
            self.thread.start()
            self.image_thread = threading.Thread(target=self._preview_images, daemon=True)
            self.image_thread.start()
            if self.detection_enabled:
                self.detection_thread = threading.Thread(target=self._detect_board, daemon=True)
                self.detection_thread.start()

    def catalog(self):
        return {
            key: value["descriptor"]
            for key, value in self.devices.report().items()
            if value["status"] == "online"
        }

    def _display_assets(self, descriptor):
        if self.asset_resolver:
            try:
                return self.asset_resolver(descriptor)
            except (ValueError, OSError, ImportError):
                # A ROS model may use primitives or installed ROS packages only.
                return None
        return self.assets.get(descriptor["id"])

    def _robot(self, robot_id):
        from robot_application_toolkit.console_control import ConsoleControl
        from robot_application_toolkit.ros_state import RosRobotClient

        descriptor = self.catalog().get(robot_id)
        if descriptor is None or descriptor["kind"] != "robot":
            raise RuntimeError("robot is offline or has a conflicting declaration")
        with self.lock:
            if (
                robot_id in self.clients
                and self.robot_instances[robot_id] != descriptor["instance_id"]
            ):
                control = self.controls[robot_id]
                if control.snapshot()["active"]:
                    self.controls[robot_id].stop(
                        "device instance changed; explicit reconnection required"
                    )
                # Only passive clients may rebind. Never carry a control session over
                # to a replacement controller (even if its device ID is identical).
                if not self.clients[robot_id].read_only or observation_descriptor(descriptor).get(
                    "services", {}
                ).get("control"):
                    raise RuntimeError(
                        "device instance changed; inspect and reconnect the controller"
                    )
                self.controls.pop(robot_id).close()
                self.clients.pop(robot_id).close()
                self.pose_history.clear(robot_id)
                self.feedback.pop(robot_id, None)
                self.information.pop(robot_id, None)
                self.assets.pop(robot_id, None)
            if robot_id not in self.clients:
                client = RosRobotClient.from_device(
                    observation_descriptor(descriptor), mode=self.mode, timeout=0.7
                )
                self.clients[robot_id] = client
                if (
                    self.mode == "hardware"
                    and isinstance(self.store, CalibrationSessions)
                    and is_m1(descriptor)
                    and client.read_only
                ):
                    self.m1_readers[robot_id] = M1FeedbackReader(client)
                else:
                    self.m1_readers.pop(robot_id, None)
                self.controls[robot_id] = ConsoleControl(client, self.mode)
                self.robot_instances[robot_id] = descriptor["instance_id"]
                asset = self._display_assets(descriptor)
                if asset:
                    self.assets[robot_id] = asset
            return self.clients[robot_id]

    def _start_teleop(self, robot_id, key, topic):
        from rclpy.qos import qos_profile_sensor_data
        from robot_application_toolkit.teleop import TeleopConfig, TeleopGate
        from sensor_msgs.msg import Joy

        self._idle()
        if self.teleop_thread and self.teleop_thread.is_alive():
            raise RuntimeError("finish the existing SpaceMouse session first")
        if not isinstance(topic, str) or not re.fullmatch(r"(/[A-Za-z_][A-Za-z0-9_]*)+", topic):
            raise ValueError("select an absolute ROS Joy topic")
        control = self.controls[robot_id]
        control.check(key, idle=True)
        if "servo_twist" not in control.info["capabilities"]:
            raise ValueError("controller does not support velocity teaching")
        gate = TeleopGate(TeleopConfig(linear_speed=0.01, angular_speed=0.08, require_deadman=True))
        self.teleop = dict(robot_id=robot_id, topic=topic, active=True, status=gate.reason)
        gate_lock = threading.Lock()
        last_stamp = [0.0]

        def receive(message):
            stamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
            with gate_lock:
                if not 0 <= time.time() - stamp <= 0.15 or stamp <= last_stamp[0]:
                    gate.inhibit("stale_stamp")
                elif self.node.count_publishers(topic) != 1:
                    gate.inhibit("ambiguous_input_publishers")
                else:
                    gate.receive(message.axes, message.buttons, time.monotonic())
                    last_stamp[0] = stamp

        self.teleop_subscription = self.node.create_subscription(
            Joy, topic, receive, qos_profile_sensor_data
        )

        def run():
            try:
                while not self.closed.wait(0.04) and self.teleop["active"]:
                    control.check(key)
                    with gate_lock:
                        command = gate.sample(time.monotonic())
                        self.teleop["status"] = gate.reason
                    if command is not None:
                        control.execute(
                            key,
                            "twist",
                            {"linear": list(command[:3]), "angular": list(command[3:])},
                        )
            except Exception as exc:
                self.teleop["status"] = str(exc)
            finally:
                self.teleop["active"] = False
                control.stop()
                subscription = self.teleop_subscription
                self.teleop_subscription = None
                # Entity destruction must run between wait sets on the owning executor.
                # A foreign teaching thread can otherwise invalidate Humble's QoS handles.
                if self.node.executor and self.node.context.ok():
                    self.node.executor.create_task(self.node.destroy_subscription, subscription)

        self.teleop_thread = threading.Thread(target=run, daemon=True)
        self.teleop_thread.start()
        return copy.deepcopy(self.teleop)

    def _observe(self):
        from robot_application_toolkit.console_control import fresh_state

        last_info = {}
        while not self.closed.wait(0.02):
            for key, descriptor in self.catalog().items():
                if descriptor["kind"] != "robot":
                    continue
                try:
                    client = self._robot(key)
                    reader = self.m1_readers.get(key)
                    state = (
                        reader.read(require_healthy=False)
                        if reader
                        else fresh_state(client, self.mode, require_healthy=False)
                    )
                    self.pose_history.add(key, state, received_at=time.time())
                    if key not in self.information and time.monotonic() - last_info.get(key, 0) > 2:
                        last_info[key] = time.monotonic()
                        self.information[key] = client.info()
                    with self.lock:
                        self.feedback[key] = (time.monotonic(), state)
                        self.failures.pop(key, None)
                except Exception as exc:
                    self.pose_history.clear(key)
                    with self.lock:
                        self.feedback.pop(key, None)
                        self.failures[key] = str(exc)

    def _preview_images(self):
        """Encode each latest image once; slow detection never holds back the preview."""
        import cv2

        previous = None
        while not self.closed.wait(0.01):
            started = time.monotonic()
            with self.lock:
                source, identity = self.source, self.active_session
            if source is None:
                self.closed.wait(0.05)
                continue
            try:
                frame = source.read(
                    after_sequence=previous[1] if previous and previous[0] is source else 0,
                    timeout_s=0.05,
                    max_age_s=0.4,
                )
                key = (source, frame.sequence)
                if key == previous:
                    continue
                pixels = frame.image
                if pixels.shape[1] > 1280:
                    pixels = cv2.resize(
                        pixels, (1280, round(pixels.shape[0] * 1280 / pixels.shape[1]))
                    )
                ok, encoded = cv2.imencode(".jpg", pixels, [cv2.IMWRITE_JPEG_QUALITY, 80])
                if ok:
                    with self.lock:
                        if source is self.source and identity == self.active_session:
                            self.image = (
                                frame.received_at_unix,
                                frame.sequence,
                                encoded.tobytes(),
                                frame.image.shape[1::-1],
                            )
                            previous = key
            except (TimeoutError, RuntimeError):
                pass  # Old preview ages out; never claim a disconnected source is live.
            self.closed.wait(max(0, 1 / 30 - (time.monotonic() - started)))

    def _detect_board(self):
        previous = None
        while not self.closed.wait(0.1):
            with self.lock:
                source, workflow, identity = self.source, self.workflow, self.active_session
            if source is None or workflow is None:
                continue
            try:
                import cv2

                frame = source.read(timeout_s=0.1, max_age_s=0.4)
                key = (identity, frame.sequence)
                if key == previous:
                    continue
                previous = key
                observation = workflow.observe(frame.image)
                solution = self.store.solution(identity)
                if observation["found"] and solution and solution.get("intrinsics"):
                    from industry_cv import estimate_board_pose

                    intrinsic = solution["intrinsics"]
                    session = self.store.read(identity)
                    samples = session["samples"]
                    if samples and samples[0]["image_size"] == observation["image_size"]:
                        observation["pose"] = estimate_board_pose(
                            observation,
                            intrinsic["camera_matrix"],
                            intrinsic["distortion_coefficients"],
                        )
                        try:
                            observation["scene_observation"] = board_observation(
                                session,
                                solution,
                                observation,
                                stamp=frame.received_at_unix,
                                sequence=frame.sequence,
                                history=self.pose_history,
                            )
                        except ValueError as exc:
                            observation["pose_error"] = str(exc)
                    else:
                        observation["pose_error"] = "image resolution differs from calibration"
                canvas = frame.image.copy()
                for x, y in observation.get("image_points", []):
                    cv2.circle(canvas, (round(x), round(y)), 3, (80, 230, 120), -1)
                ok, encoded = cv2.imencode(".jpg", canvas)
                with self.lock:
                    if identity == self.active_session and source is self.source:
                        if observation.get("scene_observation"):
                            self.display_observation = observation["scene_observation"]
                        elif (
                            not observation.get("pose")
                            or not solution
                            or (self.display_observation or {}).get("solution_id") != solution["id"]
                        ):
                            self.display_observation = None
                        self.board = {**observation, "timestamp": frame.received_at_unix}
                        if ok:
                            self.overlay = (frame.received_at_unix, encoded.tobytes())
                        from std_msgs.msg import String

                        self.observation_publisher.publish(
                            String(
                                data=json.dumps(
                                    {
                                        "schema_version": 1,
                                        "session_id": identity,
                                        "mode": self.mode,
                                        "observation": self.board,
                                        "motion_authorized": False,
                                    },
                                    allow_nan=False,
                                )
                            )
                        )
            except Exception as exc:
                with self.lock:
                    if identity == self.active_session and source is self.source:
                        self.display_observation = None
                        self.board = {"found": False, "count": 0, "error": str(exc)}

    def _camera_image(self, camera_id):
        """Read-only, per-camera preview; browsing never changes a capture session."""
        camera = self.catalog().get(camera_id)
        if camera is None or camera["kind"] != "camera" or "health" not in camera["topics"]:
            return None
        identity = (camera["instance_id"], camera["topics"])
        with self.lock:
            if camera_id == self.active_camera_id and identity == self.camera_identity:
                return self.image
        with self.preview_lock:
            entry = self.camera_previews.get(camera_id)
            if entry and entry["identity"] != identity:
                entry["stop"].set()
                entry = None
            if entry is None and not self.closed.is_set():
                entry = dict(
                    identity=identity, image=None, used=time.monotonic(), stop=threading.Event()
                )
                self.camera_previews[camera_id] = entry
                entry["thread"] = threading.Thread(
                    target=self._camera_preview_loop, args=(camera_id, camera, entry), daemon=True
                )
                entry["thread"].start()
            if entry:
                entry["used"] = time.monotonic()
                return entry["image"]
        return None

    def _camera_preview_loop(self, camera_id, camera, entry):
        import cv2
        from industry_cv_ros.image_source import RosImageSource

        source = RosImageSource(
            camera["topics"]["image"]["name"], camera["topics"]["health"]["name"], mode=self.mode
        )
        try:
            source.start()
            sequence = 0
            while not self.closed.is_set() and not entry["stop"].wait(1 / 30):
                with self.preview_lock:
                    if time.monotonic() - entry["used"] > 5:
                        break
                try:
                    frame = source.read(after_sequence=sequence, timeout_s=0.05, max_age_s=0.4)
                    sequence = frame.sequence
                    pixels = frame.image
                    if pixels.shape[1] > 1280:
                        pixels = cv2.resize(
                            pixels, (1280, round(pixels.shape[0] * 1280 / pixels.shape[1]))
                        )
                    ok, encoded = cv2.imencode(".jpg", pixels, [cv2.IMWRITE_JPEG_QUALITY, 80])
                    if ok:
                        with self.preview_lock:
                            entry["error"] = ""
                            entry["image"] = (
                                frame.received_at_unix,
                                sequence,
                                encoded.tobytes(),
                                frame.image.shape[1::-1],
                            )
                    else:
                        with self.preview_lock:
                            entry["error"] = "JPEG 图像编码失败"
                except (TimeoutError, RuntimeError) as exc:
                    with self.preview_lock:
                        entry["error"] = str(exc) or type(exc).__name__
        finally:
            # Remove before closing: a new viewer cannot revive an expiring subscription.
            with self.preview_lock:
                if self.camera_previews.get(camera_id) is entry:
                    self.camera_previews.pop(camera_id)
            source.close()

    def select(self, identity):
        from industry_cv_ros.image_source import RosImageSource
        from robot_calibration import CameraCalibration

        self._idle()
        if self.record_thread and self.record_thread.is_alive():
            raise RuntimeError("finish teaching recording before switching sessions")
        if any(c.snapshot()["active"] for c in self.controls.values()):
            raise RuntimeError("release teaching control before switching capture sessions")
        value = self.store.read(identity)
        camera = self.catalog().get(value["camera_id"])
        if camera is None or camera["kind"] != "camera":
            raise RuntimeError("selected camera is unavailable")
        if "health" not in camera["topics"]:
            raise ValueError("capture camera must declare its mode/health topic")
        source = RosImageSource(
            camera["topics"]["image"]["name"], camera["topics"]["health"]["name"], mode=self.mode
        ).start()
        workflow = CameraCalibration(self.toolkit, value["pattern"])
        with self.lock:
            previous = self.source
            self.source, self.workflow, self.active_session = source, workflow, identity
            self.active_camera_id = value["camera_id"]
            self.camera_identity = (camera["instance_id"], camera["topics"])
            self.board = self.overlay = self.preview = self.image = None
            self.display_observation = None
            self.teaching_load(identity)
            self.teaching_plan = None
        if previous:
            previous.close()
        return value

    def _idle(self):
        if self.worker and self.worker.is_alive():
            raise RuntimeError("wait for or cancel the current calibration job")
        if self.teleop and self.teleop["active"]:
            raise RuntimeError("finish SpaceMouse teaching before capture or another operation")
        if self.teleop_thread and self.teleop_thread.is_alive():
            raise RuntimeError("wait for SpaceMouse stop cleanup before another operation")

    def _submit(self, kind, callback):
        self._idle()
        self.cancel.clear()
        self.job = {"id": uuid.uuid4().hex, "kind": kind, "status": "running", "progress": 0}
        source_session = self.active_session
        if source_session:
            self.store.event(source_session, "job_started", copy.deepcopy(self.job))

        def run():
            try:
                result = callback()
                with self.lock:
                    self.job.update(status="succeeded", result=result)
                if source_session:
                    self.store.event(
                        source_session, "job_succeeded", {"id": self.job["id"], "kind": kind}
                    )
            except Exception as exc:
                with self.lock:
                    self.job.update(
                        status="cancelled" if self.cancel.is_set() else "failed", error=str(exc)
                    )
                if source_session:
                    self.store.event(
                        source_session,
                        "job_failed",
                        {
                            "id": self.job["id"],
                            "kind": kind,
                            "status": self.job["status"],
                            "error": str(exc),
                        },
                    )

        self.worker = threading.Thread(target=run, daemon=True)
        self.worker.start()
        return copy.deepcopy(self.job)

    def _capture(self, identity, split, source=None, *, verify_feedback=None):
        from robot_calibration.geometry import board_displacement

        value = self.store.read(identity)
        handeye = value["calibration_mode"] != "intrinsic"
        client = self._robot(value["robot_id"]) if handeye else None
        camera = self.catalog().get(value["camera_id"])
        if camera is None or (camera["instance_id"], camera["topics"]) != self.camera_identity:
            raise RuntimeError("camera instance or source changed; reopen the session explicitly")
        reader, workflow = self.source, self.workflow
        if reader is None or identity != self.active_session:
            raise RuntimeError("select the capture session first")
        from robot_calibration_ros.acquisition import stationary_frames

        def check_camera():
            current = self.catalog().get(value["camera_id"])
            if (
                current is None
                or (current["instance_id"], current["topics"]) != self.camera_identity
            ):
                raise RuntimeError(
                    "camera instance or source changed; reopen the session explicitly"
                )
            if reader is not self.source or identity != self.active_session:
                raise RuntimeError("capture session changed during acquisition")

        control = self.controls[value["robot_id"]] if handeye else None
        frame, before, after, observation1, observation = stationary_frames(
            reader,
            client=client,
            mode=self.mode,
            cancel=self.cancel,
            check_camera=check_camera,
            owner=control.owner if control else None,
            observe=workflow.observe,
            feedback_reader=self.m1_readers.get(value["robot_id"]),
        )
        rejection = None
        if not observation1.get("found") or not observation.get("found"):
            rejection = "board_not_visible"
        elif min(observation1.get("count", 0), observation.get("count", 0)) < 16:
            rejection = "insufficient_board_corners"
        elif board_displacement(observation1, observation) > 2:
            rejection = "board_motion"
        retain_unobserved = source and source.get("capture_policy") == "retain_unobserved"
        if (
            rejection in {"board_not_visible", "insufficient_board_corners"}
            and not retain_unobserved
        ):
            raise RuntimeError(
                "calibration board is not visible at this taught pose; "
                "select points that keep the board inside the camera view"
            )
        if rejection == "board_motion" and not retain_unobserved:
            displacement = board_displacement(observation1, observation)
            raise RuntimeError(
                "board was not stable across independent frames: "
                f"{displacement:.3f} px exceeds 2 px"
            )
        if self.cancel.is_set():
            raise RuntimeError("capture cancelled")
        if verify_feedback:
            verify_feedback(before)
            verify_feedback(after)
        return self.store.append(
            identity,
            image=frame.image,
            before=before,
            after=after,
            observation=observation,
            timestamp=frame.received_at_unix,
            split=split,
            source=source,
            rejection_reason=rejection,
        )

    def _check_calibration_ready(self, identity):
        readiness = calibration_readiness(self.store.read(identity))
        if not readiness["ready"]:
            raise ValueError("尚无已采集图像，请先采图再运行标定。")

    def _solve_job(self, identity):
        self._check_calibration_ready(identity)
        log_path = self.store.directory(identity) / ("solve_" + uuid.uuid4().hex[:12] + ".log")
        environment = dict(
            os.environ,
            OPENBLAS_NUM_THREADS="1",
            OMP_NUM_THREADS="1",
            MKL_NUM_THREADS="1",
            MPLBACKEND="Agg",
        )
        with log_path.open("w") as log:
            process = subprocess.Popen(
                [
                    sys.executable,
                    "-m",
                    "robot_calibration.worker",
                    "--root",
                    str(self.store.root.parent),
                    "--toolkit",
                    str(self.toolkit),
                    "--mode",
                    self.mode,
                    "--session",
                    identity,
                ],
                stdout=log,
                stderr=subprocess.STDOUT,
                env=environment,
            )
            try:
                while process.poll() is None:
                    if self.cancel.wait(0.1):
                        raise RuntimeError("calibration cancelled; incomplete output retained")
                if process.returncode != 0:
                    raise RuntimeError("calibration worker failed: " + log_path.read_text()[-2000:])
            finally:
                if process.poll() is None:
                    process.terminate()
                    try:
                        process.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait(timeout=3)
        result = self.store.solution(identity)
        return {"id": result["id"], "status": result["status"]}

    def _replay(self, key, confirmed):
        from robot_calibration.geometry import pose_distance

        if confirmed is not True or self.preview is None:
            raise ValueError("review the replay and confirm the board/tool setup and clear path")
        preview = self.preview
        if time.monotonic() - preview["created"] > 60:
            raise ValueError("replay preview expired; inspect a fresh starting state")
        plan = preview["plan"]
        value = self.store.read(plan["source_session"])
        control = self.controls[value["robot_id"]]
        state = control.check(key, idle=True)
        delta, angle = pose_distance(state["tcp_pose"], plan["start"])
        if delta > 0.001 or angle > 0.01 or state["frames"] != plan["frames"]:
            raise ValueError("robot moved or frames changed after replay preview")
        self.preview = None
        # New observations go into a new session and never overwrite their source.
        target = self.store.create(
            robot_id=value["robot_id"],
            camera_id=value["camera_id"],
            pattern=value["pattern"],
            calibration_mode=value["calibration_mode"],
            scara=value.get("scara"),
            intrinsics_source=value.get("intrinsics_source"),
            frames=value["frames"],
            name=value["name"] + " · 重采",
            board_frame=value["board_frame"],
            setup_id=value["setup_id"],
        )
        self.active_session = target["id"]
        self.store.event(target["id"], "replay_started", plan)
        try:
            for index, point in enumerate(plan["waypoints"]):
                if self.cancel.is_set():
                    raise RuntimeError("replay cancelled")
                motion = control.execute(key, "move_pose", {**plan, "pose": point["pose"]})
                deadline = time.monotonic() + motion.get("duration", 30) + 10
                while True:
                    control.check(key)
                    if self.cancel.is_set() or time.monotonic() >= deadline:
                        raise RuntimeError("replay interrupted or motion timed out")
                    result = control.client.motion(motion["id"])
                    if result["status"] in {"succeeded", "cancelled", "aborted"}:
                        if result["status"] != "succeeded":
                            raise RuntimeError("recorded pose was not reached: " + result["status"])
                        break
                    self.cancel.wait(0.05)
                if self.cancel.wait(0.7):
                    raise RuntimeError("replay cancelled")
                self._capture(
                    target["id"],
                    point["split"],
                    source={"session": value["id"], "sample": point["id"]},
                )
                with self.lock:
                    self.job["progress"] = index + 1
            self.store.event(target["id"], "replay_completed", {"count": len(plan["waypoints"])})
            return {"session": target["id"], "captured": len(plan["waypoints"])}
        except Exception as exc:
            self.store.event(target["id"], "replay_failed", {"error": str(exc)})
            raise
        finally:
            control.stop()

    def live(self, camera_id=None):
        """Small memory-only snapshot for high-rate display, independent of session IO."""
        requested_image = self._camera_image(camera_id) if camera_id is not None else None
        with self.lock:
            now = time.monotonic()
            robots = []
            for key in self.clients:
                entry = self.feedback.get(key)
                state = entry[1] if entry and now - entry[0] < 0.2 else None
                reason = None
                try:
                    if state is None:
                        raise ValueError("等待新鲜机器人反馈")
                    validate_capture_state(state, self.mode)
                except ValueError as exc:
                    reason = str(exc)
                robots.append(
                    dict(
                        id=key,
                        state=state,
                        error=self.failures.get(key),
                        control=self.controls[key].snapshot(),
                        capture_ready=reason is None,
                        capture_reason=reason,
                    )
                )
            board = (self.board or {}) if camera_id in (None, self.active_camera_id) else {}
            image = requested_image if camera_id is not None else self.image
            return dict(
                session_id=self.active_session,
                camera_id=camera_id if camera_id is not None else self.active_camera_id,
                robots=robots,
                image=dict(
                    timestamp=image[0],
                    sequence=image[1],
                    fresh=0 <= time.time() - image[0] < 0.5,
                    image_size=image[3] if len(image) > 3 else None,
                )
                if image
                else None,
                board={
                    key: board[key]
                    for key in ("found", "count", "timestamp", "image_size", "error", "pose_error")
                    if key in board
                },
                scene_observation=self._scene_observation(board),
            )

    def _scene_observation(self, board):
        """Return only a current, time-paired observation in the selected session."""
        if not board or board.get("found") is False:
            return None
        # A newly detected frame can arrive before its bracketing robot feedback.
        # Keep the previous measurement only for its ORIGINAL lifetime; never
        # re-stamp it or attach it to the later robot pose while waiting.
        observation = board.get("scene_observation") or self.display_observation
        if (
            not observation
            or observation["session_id"] != self.active_session
            or not observation["timestamp"] <= time.time() < observation["expires_unix"]
        ):
            return None
        if observation["robot_id"]:
            feedback = self.feedback.get(observation["robot_id"])
            if (
                not feedback
                or time.monotonic() - feedback[0] >= 0.2
                or feedback[1]["frames"] != observation["frames"]
            ):
                return None
        return observation

    def _display_model(self, key, descriptor, info):
        if self.descriptions:
            display = self.descriptions.snapshot(key, descriptor["instance_id"])
            if display is not None:
                return display
        # Legacy controllers can also share packaged assets by declared model name.
        if key not in self.assets and not any(
            info.get("name") and self.information.get(other, {}).get("name") == info["name"]
            for other in self.assets
        ):
            return dict(model_source=None, model_url=None)
        url = f"/calibration-assets/robot/{key}/model.urdf"
        if info.get("model_sha256"):
            url += "?revision=" + info["model_sha256"]
        return dict(model_source="local", model_url=url)

    def state(self, *, details=True):
        catalog = self.catalog()
        with self.lock:
            robots = []
            for key, descriptor in catalog.items():
                if descriptor["kind"] != "robot":
                    continue
                entry = self.feedback.get(key)
                state = entry[1] if entry and time.monotonic() - entry[0] < 0.5 else None
                info = self.information.get(key, {})
                robots.append(
                    dict(
                        id=key,
                        state=state,
                        error=self.failures.get(key),
                        info=info,
                        **self._display_model(key, descriptor, info),
                        dashboard_url=self.assets.get(key, {}).get("dashboard"),
                        control=self.controls[key].snapshot() if key in self.controls else None,
                        read_only=getattr(self.clients.get(key), "read_only", False)
                        or info.get("kinematics") == "m1pro_scara",
                    )
                )
            board = copy.deepcopy(self.board)
            if board:
                board["fresh"] = 0 <= time.time() - board.get("timestamp", 0) < 0.5
            snapshot = dict(
                mode=self.mode,
                robots=robots,
                cameras=[
                    {"id": key, "descriptor": d}
                    for key, d in catalog.items()
                    if d["kind"] == "camera"
                ],
                selected={"id": self.active_session} if self.active_session else None,
                board=board,
                job=copy.deepcopy(self.job),
            )
            if not details:
                return snapshot
            identity = self.active_session
            current = self.job["id"] if self.worker and self.worker.is_alive() else None
            snapshot.update(
                teleop=copy.deepcopy(self.teleop),
                default_pattern=self.default_pattern,
                teaching=self.teaching_summary(),
            )
        # Persistence may wait for a capture's atomic write. Never hold the live
        # feedback/image lock while waiting for disk or the session store lock.
        selected = self.store.read(identity) if identity else None
        if selected:
            started = {
                e["details"]["id"]: e["details"]
                for e in selected["events"]
                if e["kind"] == "job_started"
            }
            finished = {
                e["details"]["id"]
                for e in selected["events"]
                if e["kind"] in {"job_succeeded", "job_failed"}
            }
            selected["unfinished_jobs"] = [
                v for k, v in started.items() if k not in finished and k != current
            ]
        solution = self.store.solution(identity) if identity else None
        sessions = self.store.list()
        snapshot.update(
            sessions=sessions,
            selected=selected,
            solution=solution,
            calibration_readiness=calibration_readiness(selected) if selected else None,
            scene=self.scene(selected, sessions=sessions),
        )
        with self.lock:
            if identity != self.active_session:
                raise RuntimeError("selected session changed while reading; refresh state")
        return snapshot

    def scene(self, selected, *, sessions=None):
        """Publish explicit frame edges, never guessed inter-robot placements."""
        from robot_application_toolkit.tool_geometry import pose_matrix

        edges, cameras, boards = [], {}, {}
        if selected is None:
            return {"edges": [], "cameras": [], "boards": [], "root": None}
        with self.lock:
            feedback_snapshot = dict(self.feedback)
            observed = self._scene_observation(self.board)
        latest = {}
        for summary in reversed(self.store.list() if sessions is None else sessions):
            if summary.get("setup_id") != selected["setup_id"] or not summary["solutions"]:
                continue
            latest[
                (
                    summary["robot_id"],
                    summary["camera_id"],
                    summary["board_frame"],
                    summary["calibration_mode"],
                )
            ] = summary
        for summary in latest.values():
            feedback = feedback_snapshot.get(summary["robot_id"])
            if not feedback or time.monotonic() - feedback[0] >= 0.5:
                continue
            if feedback[1]["frames"] != summary["frames"]:
                continue
            result = self.store.solution(summary["id"])
            handeye = result.get("handeye")
            if not handeye:
                continue
            base, tcp = (f"robot/{summary['robot_id']}/{frame}" for frame in ("base", "tcp"))
            camera, board = "camera/" + summary["camera_id"], "board/" + summary["board_frame"]
            if summary["calibration_mode"] in {"eye_in_hand", "scara_eye_in_hand"}:
                chain = [
                    (tcp, camera, handeye["cam2end_matrix"]),
                    (base, board, handeye["target2base_matrix"]),
                ]
            else:
                chain = [
                    (camera, base, handeye["base2cam_matrix"]),
                    (tcp, board, handeye["target2end_matrix"]),
                ]
            edges.extend(
                dict(parent=a, child=b, matrix=m, source=summary["id"], candidate=True)
                for a, b, m in chain
            )
            cameras[camera] = {"id": summary["camera_id"], "frame": camera}
            samples = self.store.read(summary["id"])["samples"]
            boards[board] = dict(
                id=summary["board_frame"],
                frame=board,
                points=samples[0]["observation"].get("object_points_m", []) if samples else [],
            )
        for key, (received, state) in feedback_snapshot.items():
            if time.monotonic() - received < 0.5 and state.get("tcp_pose"):
                edges.append(
                    dict(
                        parent=f"robot/{key}/base",
                        child=f"robot/{key}/tcp",
                        matrix=pose_matrix(state["tcp_pose"]).tolist(),
                        source="measured ROS feedback",
                    )
                )
        if observed and observed["session_id"] == selected["id"]:
            edges.append(observed["edge"])
            boards[observed["board"]["frame"]] = observed["board"]
        return dict(
            root=f"robot/{selected['robot_id']}/base"
            if selected["robot_id"]
            else "camera/" + selected["camera_id"],
            edges=edges,
            cameras=list(cameras.values()),
            boards=list(boards.values()),
        )

    def get(self, path):
        if not (
            path == "/calibration"
            or path.startswith(
                ("/api/calibration/", "/calibration-assets/", "/calibration-reports/")
            )
        ):
            return None
        self._start()
        if path == "/calibration":
            return (
                200,
                files("robot_calibration_ros")
                .joinpath("profiles/calibration/calibration.html")
                .read_bytes(),
                "text/html; charset=utf-8",
            )
        if path == "/api/calibration/state":
            return 200, json.dumps(self.state(), allow_nan=False).encode(), "application/json"
        lens = re.fullmatch(r"/api/calibration/cameras/([A-Za-z0-9_]+)/intrinsics", path)
        if lens:
            options = intrinsic_candidates(self.intrinsic_stores, lens.group(1))
            return 200, json.dumps(options, allow_nan=False).encode(), "application/json"
        if path == "/api/calibration/patterns":
            from robot_calibration import CameraCalibration

            patterns = CameraCalibration.pattern_configurations(self.toolkit)
            return 200, json.dumps(patterns, allow_nan=False).encode(), "application/json"
        if path in {
            "/calibration-assets/toolkit/chessboard-config.js",
            "/calibration-assets/toolkit/pattern-modal.js",
        }:
            script = self.toolkit / "web/static/js" / path.rsplit("/", 1)[1]
            return 200, script.read_bytes(), "text/javascript"
        if path == "/api/calibration/live":
            return 200, json.dumps(self.live(), allow_nan=False).encode(), "application/json"
        camera_route = re.fullmatch(r"/api/calibration/cameras/([^/]+)/(live|preview\.jpg)", path)
        if camera_route:
            camera_id, resource = camera_route.groups()
            camera_id = unquote(camera_id)
            if resource == "live":
                return (
                    200,
                    json.dumps(self.live(camera_id), allow_nan=False).encode(),
                    "application/json",
                )
            preview = self._camera_image(camera_id)
            if preview and 0 <= time.time() - preview[0] < 0.5:
                return 200, preview[2], "image/jpeg"
            camera = self.catalog().get(camera_id)
            with self.preview_lock:
                error = self.camera_previews.get(camera_id, {}).get("error")
            if not camera:
                error = "相机未出现在 ROS 设备目录中"
            elif preview:
                error = f"图像年龄 {time.time() - preview[0]:.3f} s，不在有效范围 [0, 0.500) s" + (
                    f"；{error}" if error else ""
                )
            elif not error:
                error = "尚未收到可显示的 ROS 图像或健康状态"
            return (
                503,
                json.dumps({"error": f"相机 {camera_id}：{error}"}, ensure_ascii=False).encode(),
                "application/json",
            )
        if path == "/api/calibration/preview.jpg":
            with self.lock:
                preview = self.image
            if preview and 0 <= time.time() - preview[0] < 0.5:
                return 200, preview[2], "image/jpeg"
            return (
                503,
                json.dumps({"error": "当前标定相机未提供有效期 0.5 s 内的图像"}).encode(),
                "application/json",
            )
        if path == "/api/calibration/board.jpg":
            if self.overlay and 0 <= time.time() - self.overlay[0] < 0.5:
                return 200, self.overlay[1], "image/jpeg"
            return (
                503,
                json.dumps({"error": "尚无有效期 0.5 s 内的标定板检测叠加图"}).encode(),
                "application/json",
            )
        if path.startswith("/calibration-assets/web/"):
            name = path.removeprefix("/calibration-assets/web/")
            if name not in {
                "calibration.js",
                "calibration.css",
                "calibration_scene.js",
                "calibration_heartbeat.js",
            }:
                raise ValueError("unknown console asset")
            return (
                200,
                files("robot_calibration_ros")
                .joinpath("profiles/calibration/" + name)
                .read_bytes(),
                mimetypes.guess_type(name)[0],
            )
        from .assets import viewer_asset

        if path.startswith("/calibration-assets/descriptions/"):
            return self.descriptions.get(path)
        resource = viewer_asset(path, self.assets, self.information)
        if resource is not None:
            return resource
        if path.startswith("/calibration-reports/"):
            identity, name = unquote(path.removeprefix("/calibration-reports/")).split("/", 1)
            file = safe_child(self.store.directory(identity), name)
        else:
            return 404, b"{}", "application/json"
        if not file.is_file() or file.suffix.lower() not in {
            ".js",
            ".stl",
            ".urdf",
            ".dae",
            ".png",
            ".jpg",
            ".html",
            ".json",
            ".css",
            ".txt",
        }:
            raise ValueError("unknown artifact")
        return (
            200,
            file.read_bytes(),
            mimetypes.guess_type(file.name)[0] or "application/octet-stream",
        )

    def post(self, path, payload):
        self._start()
        action = path.removeprefix("/api/calibration/")
        if action == "pattern_preview":
            # Stateless form edits do not enter the control transaction history.
            from robot_calibration import CameraCalibration

            pattern, png = CameraCalibration.preview_pattern(self.toolkit, payload["pattern"])
            return dict(pattern=pattern, png=base64.b64encode(png).decode("ascii"))
        if action == "heartbeat":
            self.controls[payload["robot_id"]].heartbeat(payload["session_key"])
            return {"ok": True}
        if action == "stop":
            self.cancel.set()
            self.record_stop.set()
            if self.teleop:
                self.teleop["active"] = False
            control = self.controls.get(payload.get("robot_id"))
            if control:
                if (
                    control.client.read_only
                    or self.information.get(payload.get("robot_id"), {}).get("kinematics")
                    == "m1pro_scara"
                ):
                    raise RuntimeError(
                        "read-only robot: use its existing controller for stop/recovery"
                    )
                control.stop(external=True)
                if self.teleop_thread and self.teleop_thread.is_alive():
                    self.teleop_thread.join(timeout=3)
                    if self.teleop_thread.is_alive():
                        raise RuntimeError(
                            "SpaceMouse cleanup still pending; inspect before recovery"
                        )
                if (control.snapshot()["fault"] or "").startswith("cleanup_failed"):
                    raise RuntimeError(control.snapshot()["fault"])
            return {"ok": True, "control": control.snapshot() if control else None}
        request_id = payload.get("request_id")
        if not isinstance(request_id, str) or not 1 <= len(request_id) <= 128:
            raise ValueError("unique request_id required; unknown results must not be retried")
        fingerprint = hashlib.sha256(
            json.dumps([path, payload], sort_keys=True).encode()
        ).hexdigest()
        with self.post_lock:
            previous = self.requests.get(request_id)
            if previous:
                if previous[0] != fingerprint:
                    raise ValueError("request_id conflict")
                if previous[2]:
                    raise RuntimeError(previous[2])
                return copy.deepcopy(previous[1])
            # Never evict records within this console process and inadvertently re-execute.
            if len(self.requests) >= 4096:
                raise RuntimeError(
                    "console transaction history full; restart when all work is stopped"
                )
            try:
                result = self._post(action, payload)
                self.requests[request_id] = (fingerprint, copy.deepcopy(result), None)
                return result
            except Exception as exc:
                self.requests[request_id] = (fingerprint, None, str(exc))
                raise

    def _post(self, action, payload):
        from robot_application_toolkit.console_control import fresh_state

        if action == "create":
            self._idle()
            if self.record_thread and self.record_thread.is_alive():
                raise RuntimeError("finish teaching recording before creating another session")
            handeye = payload["calibration_mode"] != "intrinsic"
            state = (
                fresh_state(self._robot(payload["robot_id"]), self.mode, require_healthy=False)
                if handeye
                else None
            )
            camera = self.catalog().get(payload["camera_id"])
            if camera is None or camera["kind"] != "camera":
                raise ValueError("select an online camera")
            origin = payload.get("intrinsics_source")
            if origin is not None:
                if handeye and payload["calibration_mode"] == "scara_eye_in_hand":
                    options = intrinsic_candidates(self.intrinsic_stores, payload["camera_id"])
                else:
                    raise ValueError("所选内参只适用于 SCARA 手眼会话")
                fields = ("source", "session_id", "solution_id")
                match = next((c for c in options if {k: c[k] for k in fields} == origin), None)
                if not match or any(
                    payload["scara"].get(k) != match[k]
                    for k in ("image_size", "camera_matrix", "distortion_coefficients")
                ):
                    raise ValueError("内参与相机或所选标定结果不一致，请重新选择")
                image = self._camera_image(payload["camera_id"])
                if (
                    not image
                    or not 0 <= time.time() - image[0] < 0.5
                    or list(image[3]) != match["image_size"]
                ):
                    raise ValueError("等待与内参分辨率一致的相机原图")
                origin = {
                    k: match[k] for k in (*fields, "camera_id", "setup_id", "rms_px", "accepted")
                }
            value = self.store.create(
                robot_id=payload.get("robot_id") if handeye else None,
                camera_id=payload["camera_id"],
                pattern=payload["pattern"],
                calibration_mode=payload["calibration_mode"],
                scara=payload.get("scara"),
                intrinsics_source=origin,
                frames=state["frames"] if handeye else None,
                name=payload.get("name", ""),
                board_frame=payload["board_frame"],
                setup_id=payload["setup_id"],
            )
            return self.select(value["id"])
        if action == "select":
            return self.select(payload["id"])
        if action in {"acquire", "recover", "teach"}:
            if self.information.get(payload["robot_id"], {}).get(
                "kinematics"
            ) == "m1pro_scara" or is_m1(self.catalog().get(payload["robot_id"], {})):
                raise ValueError(
                    "M1 Pro uses shared commands; this console supports observation only"
                )
            if action == "recover":
                self._idle()
                robot_id = payload["robot_id"]
                control = self.controls.get(robot_id)
                if control and (control.snapshot()["active"] or control.snapshot()["stopping"]):
                    raise RuntimeError("stop the existing teaching session before reconnecting")
                # Explicit reconnection discards the old server fence; it never reacquires a lease.
                with self.lock:
                    if control:
                        control.close()
                        self.clients.pop(robot_id).close()
                        self.controls.pop(robot_id)
                    self.information.pop(robot_id, None)
                    client = self._robot(robot_id)
                    self.information[robot_id] = client.info()
                return self.controls[robot_id].acknowledge()
            self._robot(payload["robot_id"])
            control = self.controls[payload["robot_id"]]
            if action == "acquire":
                self._idle()
                return {
                    "session_key": control.acquire(
                        interlock_confirmed=payload.get("interlock_confirmed")
                    )
                }
            self._idle()
            try:
                return control.execute(
                    payload["session_key"], payload["operation"], payload.get("arguments")
                )
            except Exception:
                control.stop("teaching command failed; inspect state before recovery")
                raise
        if action == "spacemouse":
            return self._start_teleop(payload["robot_id"], payload["session_key"], payload["topic"])
        if not self.active_session:
            raise ValueError("create or select a capture session first")
        identity = self.active_session
        value = self.store.read(identity)
        if action in {
            "record_point",
            "import_teaching",
            "record_start",
            "record_stop",
            "record_clear",
            "sample_teaching",
            "plan_teaching",
        }:
            return self.teaching_command(action, payload)
        if action == "run_teaching":
            if (
                payload.get("session_id") != identity
                or payload.get("robot_id") != value["robot_id"]
                or payload.get("camera_id") != value["camera_id"]
            ):
                raise ValueError("selected robot/camera must match the teaching session")
            if self.record_thread and self.record_thread.is_alive():
                raise RuntimeError("finish teaching recording before executing")
            if type(payload.get("solve", True)) is not bool:
                raise ValueError("solve must be boolean")
            return self._submit(
                "automatic",
                lambda: self._run_teaching(
                    payload["session_key"],
                    payload.get("setup_confirmed"),
                    payload.get("solve", True),
                ),
            )
        if action == "capture":
            if (
                payload.get("camera_id", value["camera_id"]) != value["camera_id"]
                or payload.get("session_id", identity) != identity
            ):
                raise ValueError("preview camera/session differs from the capture session")
            return self._submit("capture", lambda: self._capture(identity, payload["split"]))
        if action == "solve":
            self._idle()
            self._check_calibration_ready(identity)
            return self._submit("solve", lambda: self._solve_job(identity))
        if action == "preview_replay":
            self._idle()
            state = fresh_state(self._robot(value["robot_id"]), self.mode)
            plan = self.store.replay_plan(
                identity,
                state,
                workspace_min=payload["workspace_min"],
                workspace_max=payload["workspace_max"],
                sample_ids=payload.get("sample_ids"),
            )
            self.preview = {"plan": plan, "created": time.monotonic()}
            return plan
        if action == "replay":
            return self._submit(
                "replay",
                lambda: self._replay(payload["session_key"], payload.get("setup_confirmed")),
            )
        raise ValueError("unknown calibration operation")

    def close(self):
        self.closed.set()
        self.cancel.set()
        self.record_stop.set()
        if self.record_thread:
            self.record_thread.join(timeout=3)
        with self.preview_lock:
            previews = list(self.camera_previews.values())
        for entry in previews:
            entry["stop"].set()
            entry["thread"].join(timeout=5)
        for control in list(self.controls.values()):
            control.close()
        if self.teleop_thread:
            self.teleop_thread.join(timeout=3)
        if self.worker:
            self.worker.join(timeout=5)
        if self.thread:
            self.thread.join(timeout=3)
        for thread in (self.image_thread, self.detection_thread):
            if thread:
                thread.join(timeout=3)
        if self.source:
            self.source.close()
        if self.descriptions:
            self.descriptions.close()
        if self.devices:
            self.devices.close()
        if self.observation_publisher:
            self.node.destroy_publisher(self.observation_publisher)
        for client in self.clients.values():
            client.close()
