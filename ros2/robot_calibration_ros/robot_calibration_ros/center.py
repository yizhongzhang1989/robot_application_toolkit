"""Shared calibration workspace. Deployment, archives and activation policy are injected."""

import json
import math
import mimetypes
import threading
import time
from importlib.resources import files
from urllib.parse import unquote

from robot_calibration.capture import ID, CaptureSessions, atomic_json, safe_child

from .fixed_localization import FixedLocalization
from .plane_calibration.console import PlaneConsole
from .point_capture import PointCapture

WEB = files("robot_calibration_ros").joinpath("profiles/center")
TCP_ACTIONS = {
    "connect",
    "camera",
    "create",
    "select",
    "capture",
    "exclude",
    "solve",
    "validate",
    "registry_save",
}


def response(value):
    return 200, json.dumps(value, allow_nan=False).encode(), "application/json"


def saved_pattern(session):
    detection = (session.get("reference") or {}).get("detection") or {}
    return session.get("pattern") or detection.get("pattern")


class CalibrationCenter:
    def __init__(
        self,
        *,
        node,
        station,
        mode,
        root,
        camera,
        tcp,
        catalog,
        bindings,
        history,
        catalog_options,
        catalog_export,
    ):
        self.root = root
        self.catalog = catalog
        self.catalog_options = catalog_options
        self.catalog_export = catalog_export
        self.camera = camera
        self.camera.observation_topic = "calibration_center/observation"
        self.points = PointCapture(camera, bindings, root)
        self.tcp = tcp
        self.plane = PlaneConsole(
            node=node,
            station_id=station,
            mode=mode,
            data_dir=root / "plane",
            toolkit_root=camera.toolkit,
            pattern=camera.default_pattern,
        )
        self.datums = CaptureSessions(root / "height", mode)
        self.location = FixedLocalization(camera, root / "location")
        self.history = {**history, "height": self.datums, "location": self.location.store}
        self.operations = threading.Lock()

    def start(self):
        self.camera._start()
        if "old-camera" in self.history:
            self.camera.intrinsic_stores["old-camera"] = self.history["old-camera"]
        self.tcp._start()
        self.plane._start()
        self.history.update(camera=self.camera.store, tcp=self.tcp.store, plane=self.plane.store)

    def close(self):
        self.points.stop()
        self.tcp.cancel.set()
        self.plane.cancel.set()
        self.camera.close()
        self.tcp.close()
        self.plane.close()

    def _index(self):
        rows = []
        for source, store in self.history.items():
            for item in store.list():
                solutions = item.get("solutions") or []
                latest = item.get("current_solution")
                if source.endswith("camera") and solutions:
                    latest = solutions[-1]["id"]
                rows.append(
                    dict(
                        source=source,
                        id=item["id"],
                        name=item["name"],
                        camera=item.get("camera_id"),
                        robot=item.get("robot_id"),
                        setup=item.get("setup_id"),
                        kind=item.get("calibration_mode"),
                        pattern_id=(saved_pattern(item) or {}).get("pattern_id"),
                        samples=item.get("sample_count", 0),
                        solution=latest,
                        created=item.get("created_unix", 0),
                        tool=item.get("tool_id"),
                        height=item.get("base_height_mm"),
                    )
                )
        return sorted(rows, key=lambda item: item["created"], reverse=True)

    def _archive(self, path):
        source, identity, resource = unquote(path).removeprefix("/center-records/").split("/", 2)
        store = self.history[source]
        directory = store.directory(identity)
        if resource == "pattern.json":
            # Old sessions also contain the effective board definition inline.
            pattern = saved_pattern(store.read(identity))
            if not pattern:
                raise ValueError("该会话没有标定板参数")
            return response(pattern)
        if resource == "record.json":
            session = store.read(identity)
            solution = None
            if source.endswith("camera") and session.get("solutions"):
                key = session["solutions"][-1]["id"]
                solution = {
                    "id": key,
                    **json.loads(safe_child(directory, key + "/workflow.json").read_text()),
                }
            elif session.get("current_solution"):
                key = session["current_solution"]
                solution = json.loads(safe_child(directory, key + ".json").read_text())
            return response(dict(session=session, solution=solution))
        # A report owns its assets, never its parent session or another solution.
        if source.endswith("camera") and "/" in resource:
            key, name = resource.split("/", 1)
            # list() uses the session file signature to cache summaries. Don't decode
            # the entire pose history for each image in an HTML report.
            summary = next((s for s in store.list() if s["id"] == identity), None)
            if not summary or key not in {s["id"] for s in summary["solutions"]}:
                raise ValueError("未知报告")
            target = safe_child(safe_child(directory, key), name)
        else:
            session = store.read(identity)
            allowed = {s.get("image") for s in session.get("samples", [])}
            if source == "location":
                allowed.update(s["overlay"] for s in session["samples"])
            if resource not in allowed:
                raise ValueError("未知样本")
            target = safe_child(directory, resource)
        if target.suffix.lower() not in {".html", ".png", ".jpg", ".jpeg", ".json", ".js", ".css"}:
            raise ValueError("不支持的报告资源")
        return (
            200,
            target.read_bytes(),
            mimetypes.guess_type(target.name)[0] or "application/octet-stream",
        )

    def get(self, path):
        if path == "/center":
            # Load the current 8098 component from the installed calibration package.
            _, body, mime = self.camera.get("/calibration")
            page = body.decode().replace("相机标定控制台", "工位标定中心")
            page = page.replace("</head>", '<link rel="stylesheet" href="/center.css"></head>')
            page = page.replace(
                "</body>",
                WEB.joinpath("center.html").read_text()
                + '<script type="module" src="/center.js"></script></body>',
            )
            return 200, page.encode(), mime
        if path in {"/center.js", "/center.css"}:
            return 200, WEB.joinpath(path[1:]).read_bytes(), mimetypes.guess_type(path)[0]
        if path == "/api/center/records":
            return response(self._index())
        if path == "/api/center/catalog/active":
            return response(self.catalog.read_active())
        if path.startswith("/api/center/catalog/version/"):
            setup, version = path.removeprefix("/api/center/catalog/version/").split("/", 1)
            return response(self.catalog.read(setup, version))
        if path.startswith("/api/center/catalog/options/"):
            setup = path.removeprefix("/api/center/catalog/options/")
            return response(
                dict(
                    status=self.catalog.status(),
                    versions=self.catalog.versions(),
                    options=self.catalog_options(self.history, setup),
                )
            )
        if path.startswith("/api/center/location/"):
            return response(self.location.options(path.removeprefix("/api/center/location/")))
        if path.startswith("/center-records/"):
            return self._archive(path)
        if path.startswith(("/api/tcp/", "/tcp-records/")):
            return self.tcp.get(path)
        if path.startswith(("/api/plane/", "/plane-records/")):
            return self.plane.get(path)
        if path == "/api/calibration/state":
            data = self.points.annotate(self.camera.state())
            data.pop("tcp_dashboard_port", None)
            return response(data)
        if path.startswith(("/api/calibration/", "/calibration-assets/", "/calibration-reports/")):
            return self.camera.get(path)
        return None

    def _measure_height(self, payload):
        """One independent height reading per record; the instrument measures the flange."""
        ident = payload.get("request_id")
        setup = payload.get("setup_id")
        measured = payload.get("flange_height_mm")
        source = payload.get("source")
        if not all(isinstance(s, str) and ID.fullmatch(s) for s in (ident, setup)):
            raise ValueError("请填写有效的安装批次")
        if (
            type(measured) not in (float, int)
            or not math.isfinite(measured)
            or not isinstance(source, str)
            or not source.strip()
            or len(source) > 256
            or payload.get("confirmed") is not True
        ):
            raise ValueError("请填写实测法兰基准高度、测量来源并确认对准")
        directory = self.datums.directory(ident)
        if directory.exists():
            previous = self.datums.read(ident)
            if previous["request"] != payload:
                raise ValueError("请求 ID 冲突")
            return previous
        view = self.tcp.view()
        robot = view["robot"]
        state = robot["state"]
        if not view["scara"] or robot["id"] != payload.get("robot_id") or not state:
            raise ValueError("请先连接目标 SCARA 机器人")
        if view["stationary_error"]:
            raise ValueError(view["stationary_error"])
        if state["instance_id"] != payload.get("instance_id") or state["frames"] != payload.get(
            "frames"
        ):
            raise ValueError("机器人实例或工具配置改变，请重新核对")
        flange_z = view["flange_to_base"][2][3] * 1000
        record = dict(
            schema_version=1,
            acquisition_mode=self.camera.mode,
            id=ident,
            setup_id=setup,
            robot_id=robot["id"],
            created_unix=time.time(),
            name=source,
            request=payload,
            sample_count=1,
            base_height_mm=measured - flange_z,
            flange_z_mm=flange_z,
            measured_flange_height_mm=measured,
            feedback=state,
            scope="vertical_datum_only",
            physical_accuracy_verified=False,
            controller_frame_installed=False,
        )
        directory.mkdir(parents=True)
        atomic_json(directory / "session.json", record)
        return record

    def post(self, path, payload):
        if path == "/api/calibration/stop":
            self.tcp.cancel.set()
            self.plane.cancel.set()
            if self.points.stop():
                return {"ok": True, "cancel_requested": True}
            if self.points.available(payload.get("robot_id")):
                self.camera.cancel.set()
                self.camera.record_stop.set()
                return {"ok": True, "no_motion_owned": True}
            return self.camera.post(path, payload)
        if path == "/api/calibration/heartbeat" and self.points.heartbeat(payload):
            return {"ok": True}
        if path in {"/api/calibration/heartbeat", "/api/calibration/pattern_preview"}:
            return self.camera.post(path, payload)
        # One operation at a time across panels. Stop and lease heartbeats bypass this.
        if not self.operations.acquire(blocking=False):
            raise ValueError("其他标定操作尚未结束，请核对当前进度")
        try:
            if path == "/api/calibration/point_plan":
                return self.points.preview(payload)
            if path == "/api/calibration/point_run":
                return self.points.start(payload)
            if path == "/api/calibration/point_recover":
                return self.points.recover(payload)
            if path.startswith("/api/calibration/"):
                return self.camera.post(path, payload)
            self.camera._idle()
            if (self.camera.record_thread and self.camera.record_thread.is_alive()) or any(
                c.snapshot()["active"] or c.snapshot()["stopping"]
                for c in list(self.camera.controls.values())
            ):
                raise ValueError("请先结束示教、录制或控制会话")
            if path == "/api/center/height":
                return self._measure_height(payload)
            if path == "/api/center/location":
                return self.location.capture(payload)
            if path in {"/api/center/catalog/preview", "/api/center/catalog/save"}:
                setup = payload["setup_id"]
                data = self.catalog_export(self.history, setup).build(payload["keys"])
                if path.endswith("/preview"):
                    return dict(manifest=self.catalog.describe(setup, data), **data)
                return self.catalog.save(setup, data, payload["version"])
            if path == "/api/center/catalog/activate":
                return self.catalog.activate(
                    payload["setup_id"],
                    payload["version"],
                    revision=payload["revision"],
                    confirmed=payload.get("confirmed"),
                    note=payload.get("note"),
                )
            for prefix, console in (("/api/tcp/", self.tcp), ("/api/plane/", self.plane)):
                if not path.startswith(prefix):
                    continue
                action = path.removeprefix(prefix)
                if console is self.tcp and action not in TCP_ACTIONS:
                    raise ValueError("统一标定中心不提供 TCP 运动或在线切换")
                if action == "select":
                    selected = console.store.read(payload["id"])
                    if selected["robot_id"] != payload.get("robot_id") or (
                        console is self.plane and selected["camera_id"] != payload.get("camera_id")
                    ):
                        raise ValueError("会话与所选设备不匹配")
                if action not in {"connect", "select"}:
                    if not console.robot_id or payload.get("robot_id") != console.robot_id:
                        raise ValueError("机器人已切换，请重新连接")
                    if console is self.plane and payload.get("camera_id") != console.camera_id:
                        raise ValueError("相机已切换，请重新连接")
                return console.post(path, payload)
            raise ValueError("未知标定操作")
        finally:
            self.operations.release()
