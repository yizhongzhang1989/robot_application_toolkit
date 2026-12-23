"""Passive, operator-confirmed fixed-point sampling and local dashboard operations."""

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
import numpy as np
from industry_cv_ros.image_source import RosImageSource
from robot_application_toolkit.console_control import fresh_state
from robot_application_toolkit.ros_state import RosRobotClient
from robot_calibration.capture import safe_child
from robot_runtime_common.ros_devices import DeviceSubscriber

from ..calibration.assets import viewer_asset
from ..calibration.descriptions import RobotDescriptions
from ..calibration.scara import calibration_session, is_m1, observation_descriptor
from .geometry import flange_from_state
from .sessions import TcpSessions


class TcpConsole:
    def __init__(self, *, node, station_id, mode, data_dir, asset_resolver=None):
        self.node, self.station_id, self.mode = node, station_id, mode
        self.store = TcpSessions(data_dir, mode)
        self.lock, self.post_lock = threading.RLock(), threading.Lock()
        self.cancel = threading.Event()
        self.controls = {}
        self.devices = self.client = self.source = None
        self.robot_id = self.camera_id = self.active_session = None
        self.binding = self.instance_id = self.camera_descriptor = None
        self.requests = {}
        self.asset_resolver = asset_resolver
        self.assets, self.information = {}, {}
        self.model_error = None
        self.descriptions = self.observer = None
        self.scara = False
        self._window = self._authority = None

    def _prepare(self):
        pass

    def _start(self):
        self.devices = DeviceSubscriber(self.node, self.station_id, self.mode, subscribe_data=False)
        self.descriptions = RobotDescriptions(self.node, self.catalog, self.asset_resolver)
        self.observer = self.node.create_timer(0.025, self._observe_scara)

    def _observe_scara(self):
        # Hardware needs distinct packets over 120 ms, independent of browser polling.
        if self.scara:
            with self.lock:
                if not self.scara:
                    return
                try:
                    self._check_stationary(self._feedback())
                except (ValueError, RuntimeError, TypeError, ImportError):
                    pass  # The view and capture paths check again and report the reason.

    def _check_stationary(self, state):
        from robot_calibration.sessions import capture_authority

        try:
            authority = capture_authority(state)
            if state.get("stop_unconfirmed") or (state.get("control_lease") or {}).get("active"):
                raise ValueError("请确认停止并释放控制权")
        except (ValueError, TypeError, KeyError):
            self._window = None
            raise ValueError("请先确认停止、退出拖动并检查反馈来源") from None
        if self._window is None or authority != self._authority:
            self._window, self._authority = calibration_session(), authority
        self._window.require_stationary(state)

    def catalog(self):
        return {
            k: v["descriptor"] for k, v in self.devices.report().items() if v["status"] == "online"
        }

    @staticmethod
    def _binding(robot, base_frame):
        return dict(
            state_topic=robot["topics"]["state"],
            base_frame=robot.get("information", {}).get("base_frame") or base_frame,
            control_service=robot.get("services", {}).get("control"),
        )

    def connect(self, robot_id):
        robot = self.catalog().get(robot_id)
        if not robot or robot["kind"] != "robot":
            raise ValueError("请选择在线机器人")
        observed = observation_descriptor(robot)
        info = copy.deepcopy(observed.get("information", {}))
        asset = self.asset_resolver(robot) if self.asset_resolver else None
        model_error = None
        if not info.get("base_frame") or (asset and observed.get("services", {}).get("control")):
            metadata = RosRobotClient.from_device(observed, mode=self.mode, timeout=2)
            try:
                info.update(metadata.info())
            except (RuntimeError, ValueError) as exc:
                if not info.get("base_frame"):
                    raise
                model_error = str(exc)
                asset = None
            finally:
                metadata.close()
        base_frame = info.get("base_frame")
        if not base_frame:
            raise ValueError("机器人需要声明 base_frame 或提供只读 info 查询")
        readonly = copy.deepcopy(robot)
        readonly["services"] = {}
        client = RosRobotClient.from_device(readonly, mode=self.mode, timeout=0.5)
        with self.lock:
            old = self.client
            self.client, self.robot_id = client, robot_id
            self.instance_id = robot["instance_id"]
            self.binding = self._binding(robot, base_frame)
            self.scara = is_m1(robot) or info.get("kinematics") == "m1pro_scara"
            self._window = self._authority = None
            self.active_session = None
            self.information[robot_id] = info
            self.assets = {robot_id: asset} if asset else {}
            self.model_error = model_error
        if old:
            old.close()
        deadline = time.monotonic() + 3
        while True:
            try:
                with self.lock:
                    self._feedback()
                return dict(robot_id=robot_id, binding=self.binding)
            except (RuntimeError, ValueError):
                if time.monotonic() >= deadline:
                    raise
                time.sleep(0.05)

    def camera(self, camera_id):
        camera = self.catalog().get(camera_id) if camera_id else None
        if camera_id and (
            not camera or camera["kind"] != "camera" or "health" not in camera["topics"]
        ):
            raise ValueError("请选择发布图像和健康状态的在线相机")
        source = None
        if camera:
            source = RosImageSource(
                camera["topics"]["image"]["name"],
                camera["topics"]["health"]["name"],
                mode=self.mode,
            ).start()
        with self.lock:
            old = self.source
            self.source, self.camera_id, self.camera_descriptor = source, camera_id, camera
        if old:
            old.close()
        return dict(camera_id=camera_id)

    def _frame(self):
        camera = self.catalog().get(self.camera_id)
        if (
            not self.source
            or not camera
            or any(
                camera.get(key) != self.camera_descriptor.get(key)
                for key in ("instance_id", "topics", "frame_id")
            )
        ):
            raise ValueError("观察相机离线或来源改变，请重新选择")
        return self.source.read(timeout_s=0.5, max_age_s=0.5)

    def _feedback(self):
        robot = self.catalog().get(self.robot_id)
        if not self.client or not robot or robot["instance_id"] != self.instance_id:
            raise ValueError("机器人未连接或实例改变，请重新连接")
        binding = self._binding(robot, self.binding["base_frame"])
        if not self.scara and binding != self.binding:
            raise ValueError("机器人反馈来源改变，请重新连接")
        state = fresh_state(self.client, self.mode)
        flange_from_state(state)
        names = state.get("joint_names")
        positions = np.asarray(state.get("positions"), dtype=float)
        if (
            not isinstance(names, list)
            or not names
            or any(not isinstance(n, str) or not n for n in names)
            or len(set(names)) != len(names)
            or positions.shape != (len(names),)
            or not np.isfinite(positions).all()
        ):
            raise ValueError("需要完整、有限的实测关节反馈，不能使用目标位姿代替")
        if self.scara:
            if (
                not state.get("instance_id")
                or len(names) != 4
                or names != self.information[self.robot_id].get("joint_names")
                or state.get("stop_unconfirmed")
                or state.get("recovery_required")
            ):
                raise ValueError("请检查 SCARA 控制器实例、四轴反馈和停止状态")
            # Keep the same frozen identity used by earlier station SCARA records.
            actual = dict(
                state_topic=binding["state_topic"]["name"],
                base_frame=binding["base_frame"],
                controller_instance=state["instance_id"],
            )
            if "controller_instance" not in self.binding:
                self.binding = actual
            elif self.binding != actual:
                raise ValueError("SCARA 反馈来源改变，请重新连接")
        return state

    def _current(self, payload):
        if not self.active_session or payload.get("session_id") != self.active_session:
            raise ValueError("会话已改变，请刷新")
        return self.store.read(self.active_session)

    def capture(self, value, payload):
        if payload.get("alignment_confirmed") is not True:
            raise ValueError("请确认实际工作点已对准同一固定针尖，且针尖与工具安装未改变")
        self.cancel.clear()
        # Freeze the latest measured packet at the request, even during manual drag.
        # A later image/context check must never replace it with a later pose.
        with self.lock:
            before = copy.deepcopy(self._feedback())
            if self.scara:
                self._check_stationary(before)
        self.store.check_context(value, before, self.binding)
        preview = None
        if self.source:
            frame = self._frame()
            ok, png = cv2.imencode(".png", frame.image)
            if not ok:
                raise ValueError("无法保存观察图像")
            name = "observation_" + uuid.uuid4().hex + ".png"
            (self.store.directory(value["id"]) / name).write_bytes(png.tobytes())
            preview = dict(
                image=name,
                sha256=hashlib.sha256(png.tobytes()).hexdigest(),
                camera_id=self.camera_id,
                topics=self.camera_descriptor["topics"],
                sequence=frame.sequence,
                connection_id=frame.connection_id,
                received_at_unix=frame.received_at_unix,
            )
        self.store.check_context(value, self._feedback(), self.binding)
        if self.cancel.is_set():
            raise ValueError("采样已取消")
        return self.store.append(
            value["id"],
            before=before,
            after=before,
            binding=self.binding,
            role=payload.get("role", "fit"),
            confirmed=True,
            note=payload.get("note", ""),
            preview=preview,
        )

    def _view(self, feedback, error):
        info = self.information.get(self.robot_id, {})
        model_error = self.model_error
        if feedback and feedback["frames"].get("model_sha256") != info.get("model_sha256"):
            model_error = "模型版本与反馈不一致，请重新连接机器人"
        url = None
        if self.robot_id in self.assets and not model_error:
            url = f"/calibration-assets/robot/{self.robot_id}/model.urdf"
            if info.get("model_sha256"):
                url += "?revision=" + info["model_sha256"]
        if self.descriptions and self.robot_id and not model_error:
            display = self.descriptions.snapshot(self.robot_id, self.instance_id)
            if display:
                url, model_error = display["model_url"], display["model_error"]
        stationary_error = error
        if self.scara and feedback:
            try:
                self._check_stationary(feedback)
            except (ValueError, RuntimeError, TypeError, ImportError) as exc:
                stationary_error = str(exc)
        return dict(
            robot=dict(id=self.robot_id, info=info, model_url=url, state=feedback),
            scara=self.scara,
            stationary_error=stationary_error,
            flange_to_base=flange_from_state(feedback).tolist() if feedback else None,
            error=error,
            model_error=model_error,
        )

    def view(self):
        with self.lock:
            feedback = error = None
            if self.client:
                try:
                    feedback = self._feedback()
                except (ValueError, RuntimeError) as exc:
                    error = str(exc)
            return self._view(feedback, error)

    def state(self, details=True):
        with self.lock:
            catalog, identity = self.catalog(), self.active_session
            feedback = error = None
            if self.client:
                try:
                    feedback = self._feedback()
                except (ValueError, RuntimeError) as exc:
                    error = str(exc)
            value = self.store.read(identity) if identity else None
            return dict(
                mode=self.mode,
                robots=[
                    dict(id=k, scara=is_m1(v)) for k, v in catalog.items() if v["kind"] == "robot"
                ],
                cameras=[dict(id=k) for k, v in catalog.items() if v["kind"] == "camera"],
                sessions=self.store.list() if details else [],
                selected=value if details else ({"id": identity} if identity else None),
                solution=self.store.solution(identity) if identity and details else None,
                connection=dict(robot_id=self.robot_id, camera_id=self.camera_id),
                robot_state=feedback,
                view=self._view(feedback, error),
                error=error,
                motion_authorized=False,
                orientation_calibrated=False,
                controller_frame_installed=False,
            )

    def post(self, path, payload):
        action = path.removeprefix("/api/tcp/")
        request_id = payload.get("request_id")
        if not isinstance(request_id, str) or not 1 <= len(request_id) <= 128:
            raise ValueError("需要唯一 request_id")
        fingerprint = json.dumps([action, payload], sort_keys=True, allow_nan=False)
        with self.post_lock:
            if request_id in self.requests:
                old, result, error = self.requests[request_id]
                if old != fingerprint:
                    raise ValueError("request_id 内容冲突")
                if error:
                    raise ValueError(error)
                return copy.deepcopy(result)
            if len(self.requests) >= 4096:
                raise ValueError("请求记录已满，请重启节点后重新打开会话")
            try:
                result = self._post(action, payload)
                self.requests[request_id] = (fingerprint, copy.deepcopy(result), None)
                return result
            except Exception as exc:
                self.requests[request_id] = (fingerprint, None, str(exc))
                raise

    def _post(self, action, payload):
        if action == "connect":
            return self.connect(payload["robot_id"])
        if action == "camera":
            return self.camera(payload.get("camera_id"))
        if action in {"create", "select"} and payload.get("setup_confirmed") is not True:
            raise ValueError("请确认工作点、工具和固定针尖的安装批次")
        if action == "create":
            if "max_error_m" in payload:
                raise ValueError("已取消误差阈值设置，请刷新页面后创建会话")
            if self.robot_id != payload.get("robot_id"):
                raise ValueError("请先连接选中的机器人")
            if self.scara and not payload.get("scara"):
                raise ValueError("M1 Pro 对针必须提供实测针尖 Z 和高度来源")
            if not self.scara and payload.get("scara") is not None:
                raise ValueError("当前机器人未声明 SCARA 对针能力")
            state = self._feedback()
            value = self.store.create(
                robot_id=self.robot_id,
                setup_id=payload["setup_id"],
                tool_id=payload["tool_id"],
                name=payload.get("name", ""),
                frames=state["frames"],
                joint_names=state["joint_names"],
                scara=payload.get("scara"),
                binding=self.binding,
            )
            self.active_session = value["id"]
            return value
        if action == "select":
            value = self.store.read(payload["id"])
            self.connect(value["robot_id"])
            if bool(value.get("scara")) != self.scara:
                raise ValueError("历史标定方法与当前机器人不一致")
            self.store.check_context(value, self._feedback(), self.binding)
            self.active_session = value["id"]
            return value
        value = self._current(payload)
        if action == "capture":
            return self.capture(value, payload)
        if action == "exclude":
            return self.store.exclude(value["id"], payload["sample_id"], payload.get("reason"))
        if action == "solve":
            return self.store.solve(value["id"])
        if action == "validate":
            return self.store.validate(value["id"])
        raise ValueError("未知 TCP 标定操作；本节点不发送运动或安装工具坐标")

    def get(self, path):
        if path.startswith("/calibration-assets/descriptions/") and self.descriptions:
            return self.descriptions.get(path)
        if path == "/calibration-assets/web/calibration_scene.js":
            return (
                200,
                files("robot_calibration_ros")
                .joinpath("profiles/calibration/calibration_scene.js")
                .read_bytes(),
                "text/javascript",
            )
        resource = viewer_asset(path, self.assets, self.information)
        if resource is not None:
            return resource
        if path == "/tcp-calibration":
            return (
                200,
                files(__package__).joinpath("web/index.html").read_bytes(),
                "text/html; charset=utf-8",
            )
        if path.startswith("/tcp-assets/"):
            name = path.removeprefix("/tcp-assets/")
            if name not in {"tcp.js", "tcp.css", "tcp_scene.js"}:
                raise ValueError("未知资源")
            return (
                200,
                files(__package__).joinpath("web/" + name).read_bytes(),
                mimetypes.guess_type(name)[0],
            )
        if path == "/api/tcp/state":
            value = self.state()
        elif path == "/api/tcp/view":
            value = self.view()
        elif path == "/api/tcp/live":
            with self.lock:
                frame = self._frame()
                ok, jpg = cv2.imencode(".jpg", frame.image)
                if not ok:
                    raise ValueError("无法编码预览")
                value = dict(
                    image="data:image/jpeg;base64," + base64.b64encode(jpg.tobytes()).decode(),
                    camera_id=self.camera_id,
                    timestamp=frame.received_at_unix,
                )
        elif path == "/api/tcp/export":
            with self.lock:
                if not self.active_session:
                    raise ValueError("请先选择会话")
                value = dict(
                    session=self.store.read(self.active_session),
                    solution=self.store.solution(self.active_session),
                )
        elif path.startswith("/tcp-records/"):
            parts = path.removeprefix("/tcp-records/").split("/")
            if len(parts) != 2 or not parts[1].endswith(".png"):
                raise ValueError("未知记录")
            value = self.store.read(parts[0])
            if not any((s.get("preview") or {}).get("image") == parts[1] for s in value["samples"]):
                raise ValueError("未记录的观察图像")
            return (
                200,
                safe_child(self.store.directory(parts[0]), parts[1]).read_bytes(),
                "image/png",
            )
        else:
            return None
        return 200, json.dumps(value, allow_nan=False).encode(), "application/json"

    def close(self):
        self.cancel.set()
        if self.observer:
            self.node.destroy_timer(self.observer)
        if self.descriptions:
            self.descriptions.close()
        with self.post_lock:
            for resource in (self.source, self.client, self.devices):
                if resource:
                    resource.close()
