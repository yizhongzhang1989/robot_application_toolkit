"""Fixed-camera correspondence UI and ROS operations. Robot clients are read-only."""

import base64
import copy
import hashlib
import json
import mimetypes
import threading
import time
import uuid
from importlib.resources import files

import cv2
from industry_cv_ros.image_source import RosImageSource
from robot_application_toolkit.ros_state import RosRobotClient
from robot_calibration.capture import ID, safe_child
from robot_calibration.plane_calibration.landmarks import check_reference, detect_landmarks
from robot_calibration.plane_calibration.sessions import PlaneSessions, pose_delta, pose_values
from robot_runtime_common.ros_devices import DeviceSubscriber


class PlaneConsole:
    def __init__(
        self,
        *,
        node,
        station_id,
        mode,
        data_dir,
        asset_resolver=None,
        toolkit_root="",
        pattern=None,
    ):
        self.node, self.station_id, self.mode = node, station_id, mode
        self.store = PlaneSessions(data_dir, mode)
        self.lock = threading.RLock()
        self.post_lock = threading.Lock()
        self.cancel = threading.Event()
        self.controls = {}  # Common node cancellation contract; no robot controllers are created.
        self.devices = self.source = self.client = None
        self.camera_id = self.robot_id = self.active_session = None
        self.binding = self.runtime_ids = None
        self.snapshots, self.requests = {}, {}
        self.toolkit_root, self.pattern = toolkit_root, pattern

    def _prepare(self):
        pass

    def _start(self):
        if self.devices is None:
            self.devices = DeviceSubscriber(
                self.node, self.station_id, self.mode, subscribe_data=False
            )

    def catalog(self):
        return {
            k: v["descriptor"] for k, v in self.devices.report().items() if v["status"] == "online"
        }

    def connect(self, camera_id, robot_id):
        catalog = self.catalog()
        camera, robot = catalog.get(camera_id), catalog.get(robot_id)
        if not camera or camera["kind"] != "camera" or "health" not in camera["topics"]:
            raise ValueError("请选择在线且发布健康状态的相机")
        if not robot or robot["kind"] != "robot":
            raise ValueError("请选择在线机器人")
        base_frame = robot.get("information", {}).get("base_frame")
        if not base_frame:
            # Native controllers may expose metadata only through their read-only info RPC.
            # Close that transient client before retaining a subscription-only client.
            metadata = RosRobotClient.from_device(robot, mode=self.mode, timeout=2)
            try:
                base_frame = metadata.info().get("base_frame")
            finally:
                metadata.close()
        if not base_frame:
            raise ValueError("机器人声明或 info 查询需要提供 base_frame")
        # Strip command capabilities before constructing the client. No motion RPC is available.
        readonly = copy.deepcopy(robot)
        readonly["services"] = {}
        source = RosImageSource(
            camera["topics"]["image"]["name"], camera["topics"]["health"]["name"], mode=self.mode
        ).start()
        try:
            client = RosRobotClient.from_device(readonly, mode=self.mode, timeout=0.5)
        except Exception:
            source.close()
            raise
        with self.lock:
            old_source, old_client = self.source, self.client
            self.source, self.client = source, client
            self.camera_id, self.robot_id = camera_id, robot_id
            self.active_session = None
            self.snapshots.clear()
            self.binding = dict(
                camera_topics=camera["topics"],
                camera_frame=camera.get("frame_id"),
                robot_state_topic=robot["topics"]["state"],
                robot_info_service=robot.get("services", {}).get("control"),
                base_frame=base_frame,
            )
            self.runtime_ids = {camera_id: camera["instance_id"], robot_id: robot["instance_id"]}
        if old_source:
            old_source.close()
        if old_client:
            old_client.close()
        # Discovery and first data arrive asynchronously. Wait for valid data without
        # relaxing either freshness check; opening a session must not race discovery.
        deadline = time.monotonic() + 3
        while True:
            try:
                self._feedback()
                self._frame()
                break
            except (RuntimeError, ValueError, OSError):
                if time.monotonic() >= deadline:
                    raise
                time.sleep(0.05)
        return dict(camera_id=camera_id, robot_id=robot_id, frame_id=base_frame)

    def _check_devices(self):
        if not self.source or not self.client:
            raise ValueError("请先连接相机与机器人")
        catalog = self.catalog()
        for key, instance in self.runtime_ids.items():
            if key not in catalog or catalog[key]["instance_id"] != instance:
                raise ValueError("设备离线或实例改变，请重新打开会话")
        camera, robot = catalog[self.camera_id], catalog[self.robot_id]
        binding = dict(
            camera_topics=camera["topics"],
            camera_frame=camera.get("frame_id"),
            robot_state_topic=robot["topics"]["state"],
            robot_info_service=robot.get("services", {}).get("control"),
            base_frame=robot.get("information", {}).get("base_frame") or self.binding["base_frame"],
        )
        if binding != self.binding:
            raise ValueError("设备数据来源改变，请重新连接")

    def _feedback(self, stationary=False):
        self._check_devices()
        state = self.client.state()
        backend = "sim" if state.get("backend") == "simulation" else state.get("backend")
        if backend != self.mode or not state.get("connected") or state.get("errors"):
            raise ValueError("机器人未连接、后端不符或存在故障")
        age = state.get("feedback_age")
        if not isinstance(age, (int, float)) or not 0 <= age < 0.2:
            raise ValueError("等待新鲜机器人反馈")
        pose_values(state["tcp_pose"])
        if stationary:
            if (state.get("physical_teach") or {}).get("active") or (
                state.get("freedrive") or {}
            ).get("active"):
                raise ValueError("先结束拖动，再冻结图像与位姿")
            if state.get("mode") not in {"idle", "disabled", "physical_teach_released"}:
                raise ValueError("机器人尚未停止")
            if (state.get("control_lease") or {}).get("active"):
                raise ValueError("机器人仍由其他操作持有控制权")
        return state

    def _frame(self):
        self._check_devices()
        return self.source.read(timeout_s=0.25, max_age_s=0.5)

    def _current(self, payload):
        if not self.active_session or payload.get("session_id") != self.active_session:
            raise ValueError("会话已变化，请刷新后重试")
        return self.store.read(self.active_session)

    def _context(self, value):
        state, frame = self._feedback(), self._frame()
        self.store.check_context(
            value, state, [frame.image.shape[1], frame.image.shape[0]], self.binding
        )
        return state, frame

    def snapshot(self, value):
        self.cancel.clear()
        before = self._feedback(stationary=True)
        first = self._frame()
        deadline = time.monotonic() + 0.35
        while time.monotonic() < deadline:
            if self.cancel.wait(0.025):
                raise ValueError("冻结采样已取消")
            after = self._feedback(stationary=True)
            distance, angle = pose_delta(before["tcp_pose"], after["tcp_pose"])
            if distance > 0.0003 or angle > 0.003 or after["frames"] != before["frames"]:
                raise ValueError("机器人仍在移动，请静止后重新冻结")
        frame = self.source.read(after_sequence=first.sequence, timeout_s=2, max_age_s=0.25)
        after = self._feedback(stationary=True)
        size = [frame.image.shape[1], frame.image.shape[0]]
        self.store.check_context(value, after, size, self.binding)
        distance, angle = pose_delta(before["tcp_pose"], after["tcp_pose"])
        if distance > 0.0003 or angle > 0.003 or before["frames"] != after["frames"]:
            raise ValueError("冻结图像与机器人位姿不同步，请重新采样")
        if frame.connection_id != first.connection_id:
            raise ValueError("相机在冻结期间重新连接")
        snapshot_id = "snapshot_" + uuid.uuid4().hex[:12]
        record = dict(
            id=snapshot_id,
            session_id=value["id"],
            solution_id=value["current_solution"],
            before=before,
            after=after,
            binding=copy.deepcopy(self.binding),
            image=frame.image,
            source=dict(
                sequence=frame.sequence,
                received_at_unix=frame.received_at_unix,
                connection_id=frame.connection_id,
            ),
            timestamp=frame.received_at_unix,
            image_size=size,
        )
        with self.lock:
            self.snapshots[snapshot_id] = record
            while len(self.snapshots) > 8:
                self.snapshots.pop(next(iter(self.snapshots)))
        return dict(
            id=snapshot_id,
            session_id=value["id"],
            timestamp=frame.received_at_unix,
            image_size=size,
            tcp_pose=after["tcp_pose"],
            solution_id=value["current_solution"],
            image_url="/api/plane/snapshots/" + snapshot_id + ".jpg",
            image_raw_url="/api/plane/snapshots/" + snapshot_id + ".png",
        )

    def state(self, details=True):
        catalog = self.catalog()
        with self.lock:
            identity = self.active_session
        feedback, error = None, None
        if self.client:
            try:
                feedback = self._feedback()
            except (RuntimeError, ValueError) as exc:
                error = str(exc)
        selected = self.store.read(identity) if identity else None
        return dict(
            mode=self.mode,
            robots=[
                dict(id=k, frame_id=v.get("information", {}).get("base_frame"))
                for k, v in catalog.items()
                if v["kind"] == "robot"
            ],
            cameras=[dict(id=k) for k, v in catalog.items() if v["kind"] == "camera"],
            sessions=self.store.list() if details else [],
            selected=selected
            if details
            else (
                {k: selected[k] for k in ("id", "current_solution", "active_solution")}
                if selected
                else None
            ),
            solution=self.store.solution(identity) if identity and details else None,
            connection=dict(camera_id=self.camera_id, robot_id=self.robot_id),
            robot_state=feedback,
            error=error,
            motion_authorized=False,
            job=None,
            board=None,
            default_pattern=self.pattern,
            board_detection_available=bool(self.toolkit_root),
        )

    def post(self, path, payload):
        action = path.removeprefix("/api/plane/")
        request_id = payload.get("request_id")
        if not isinstance(request_id, str) or not 1 <= len(request_id) <= 128:
            raise ValueError("需要唯一 request_id")
        fingerprint = hashlib.sha256(
            json.dumps([action, payload], sort_keys=True, allow_nan=False).encode()
        ).hexdigest()
        with self.post_lock:
            if request_id in self.requests:
                old, result, error = self.requests[request_id]
                if old != fingerprint:
                    raise ValueError("request_id 内容冲突")
                if error:
                    raise ValueError(error)
                return copy.deepcopy(result)
            if len(self.requests) >= 4096:
                raise ValueError("操作记录已满，请重新启动界面服务")
            try:
                result = self._post(action, payload)
                self.requests[request_id] = (fingerprint, copy.deepcopy(result), None)
                return result
            except Exception as exc:
                self.requests[request_id] = (fingerprint, None, str(exc))
                raise

    def _post(self, action, payload):
        if action == "connect":
            return self.connect(payload["camera_id"], payload["robot_id"])
        if action == "select":
            value = self.store.read(payload["id"])
            self.connect(value["camera_id"], value["robot_id"])
            self._context(value)
            self.active_session = value["id"]
            return value
        if action == "create":
            if payload.get("fixed_camera_confirmed") is not True:
                raise ValueError("请确认相机固定且标定期间不移动")
            if (
                payload.get("camera_id") != self.camera_id
                or payload.get("robot_id") != self.robot_id
            ):
                raise ValueError("请先连接选中的相机和机器人")
            state, frame = self._feedback(), self._frame()
            value = self.store.create(
                camera_id=self.camera_id,
                robot_id=self.robot_id,
                frame_id=self.binding["base_frame"],
                setup_id=payload["setup_id"],
                frames=state["frames"],
                pose=state["tcp_pose"],
                image_size=[frame.image.shape[1], frame.image.shape[0]],
                binding=self.binding,
                name=payload.get("name", ""),
                plane_z_m=payload.get("plane_z_m"),
                max_error_m=payload.get("max_error_m"),
                validation_profile=payload.get("validation_profile", "standard"),
                correspondence_mode=payload.get("correspondence_mode", "free"),
                lens=payload.get("lens"),
            )
            self.active_session = value["id"]
            self.snapshots.clear()
            return value
        value = self._current(payload)
        if action == "snapshot":
            return self.snapshot(value)
        if action in {"detect_reference", "set_reference"}:
            self._context(value)
            snapshot = self.snapshots.get(payload.get("snapshot_id"))
            if not snapshot or snapshot["session_id"] != value["id"]:
                raise ValueError("底图快照已失效，请重新拍摄")
            if action == "detect_reference":
                if not self.toolkit_root:
                    raise ValueError("自动识别需要配置 toolkit_root；也可以手动添加固定点")
                detection = detect_landmarks(
                    self.toolkit_root,
                    payload.get("pattern") or self.pattern,
                    snapshot["image"],
                    payload.get("kind", "marker_centers"),
                )
                snapshot["detection"] = detection
                return detection
            detection = snapshot.get("detection") if payload.get("use_detection") is True else None
            if payload.get("use_detection") is True and detection is None:
                raise ValueError("请先识别当前底图的固定点")
            return self.store.set_reference(
                value["id"],
                image=snapshot["image"],
                anchors=detection["anchors"] if detection else payload["anchors"],
                detection=detection,
                source=snapshot["source"],
                fixed_confirmed=payload.get("fixed_confirmed"),
            )
        if action == "capture":
            snapshot = self.snapshots.get(payload.get("snapshot_id"))
            if not snapshot or snapshot["session_id"] != value["id"]:
                raise ValueError("冻结图像已失效，请重新冻结")
            self._context(value)
            if (
                payload.get("role") == "validation"
                and snapshot["solution_id"] != value["current_solution"]
            ):
                raise ValueError("请在当前求解完成后重新冻结验证点")
            reference_check = None
            if value.get("correspondence_mode") == "fixed_points" and value.get("reference"):
                detection = value["reference"].get("detection")
                reference_check = dict(status="operator_confirmation_required")
                if detection and self.toolkit_root:
                    observed = detect_landmarks(
                        self.toolkit_root,
                        detection["pattern"],
                        snapshot["image"],
                        detection["kind"],
                    )
                    reference_check = check_reference(value["reference"], observed)
            return self.store.append(
                value["id"],
                image=snapshot["image"],
                pixel=payload.get("pixel"),
                before=snapshot["before"],
                after=snapshot["after"],
                binding=snapshot["binding"],
                role=payload.get("role", "fit"),
                snapshot_id=snapshot["id"],
                source=snapshot["source"],
                anchor_id=payload.get("anchor_id"),
                alignment_confirmed=payload.get("alignment_confirmed"),
                alignment_source=payload.get("alignment_source", "operator_confirmed"),
                alignment_evidence=payload.get("alignment_evidence"),
                reference_unchanged_confirmed=payload.get("reference_unchanged_confirmed"),
                reference_check=reference_check,
            )
        if action == "exclude":
            self.store.exclude(value["id"], payload["sample_id"])
            return {"ok": True}
        if action == "solve":
            return self.store.solve(value["id"])
        if action == "validate":
            return self.store.validate(value["id"])
        if action in {"activate", "project"}:
            self._context(value)
            if action == "activate":
                return self.store.activate(value["id"])
            return self.store.project(
                value["id"], payload["pixel"], preview=payload.get("preview") is True
            )
        raise ValueError("未知平面标定操作；本节点不提供机器人运动命令")

    @staticmethod
    def jpeg(image):
        h, w = image.shape[:2]
        if w > 1280:
            image = cv2.resize(image, (1280, round(h * 1280 / w)))
        ok, data = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 85])
        if not ok:
            raise ValueError("图像编码失败")
        return data.tobytes()

    def get(self, path):
        if path == "/plane-calibration":
            return (
                200,
                files("robot_calibration_ros")
                .joinpath("profiles/plane_calibration/index.html")
                .read_bytes(),
                "text/html; charset=utf-8",
            )
        if path.startswith("/plane-assets/"):
            name = path.removeprefix("/plane-assets/")
            if name not in {"plane.js", "plane.css"}:
                raise ValueError("未知页面资源")
            return (
                200,
                files("robot_calibration_ros")
                .joinpath("profiles/plane_calibration/" + name)
                .read_bytes(),
                mimetypes.guess_type(name)[0],
            )
        if path == "/api/plane/state":
            value = self.state()
        elif path == "/api/plane/live":
            with self.lock:
                frame = self._frame()
                camera_id = self.camera_id
            value = dict(
                camera_id=camera_id,
                image_size=[frame.image.shape[1], frame.image.shape[0]],
                timestamp=frame.received_at_unix,
                sequence=frame.sequence,
                image="data:image/jpeg;base64," + base64.b64encode(self.jpeg(frame.image)).decode(),
            )
        elif path.startswith("/api/plane/snapshots/"):
            name = path.rsplit("/", 1)[-1]
            identity, suffix = name.rsplit(".", 1)
            if suffix not in {"jpg", "png"}:
                raise ValueError("不支持的冻结图像格式")
            with self.lock:
                record = self.snapshots.get(identity)
            if record is None:
                raise ValueError("冻结图像已失效")
            if suffix == "png":
                ok, data = cv2.imencode(".png", record["image"])
                if not ok:
                    raise ValueError("图像编码失败")
                return 200, data.tobytes(), "image/png"
            return 200, self.jpeg(record["image"]), "image/jpeg"
        elif path.startswith("/plane-records/"):
            parts = path.removeprefix("/plane-records/").split("/")
            if len(parts) != 2 or not ID.fullmatch(parts[0]) or not parts[1].endswith(".png"):
                raise ValueError("无效原图地址")
            file = safe_child(self.store.directory(parts[0]), parts[1])
            return 200, file.read_bytes(), "image/png"
        else:
            return None
        return 200, json.dumps(value, allow_nan=False).encode(), "application/json"

    def close(self):
        self.cancel.set()
        if self.source:
            self.source.close()
        if self.client:
            self.client.close()
        if self.devices:
            self.devices.close()
