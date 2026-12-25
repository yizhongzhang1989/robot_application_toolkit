"""One reviewed operation at a time; stopping and heartbeat never wait on vision."""

import json
import secrets
import threading
import time
from importlib.resources import files

from robot_runtime_common.tcp_catalog import digest

from .recipe import DEFAULTS, PHASES, recipe


class Job:
    def __init__(self, sha=None):
        self.sha = sha
        self.token = secrets.token_hex(24)
        self.deadline = time.monotonic() + 1.5
        self.cancelled = threading.Event()
        self.connected = threading.Event()
        self.run = None
        self.details = {}
        self.reason = ""
        self.confirmed = False
        self.recovery = None

    def cancel(self, reason):
        if not self.cancelled.is_set():
            self.reason = reason
            self.cancelled.set()
        if self.run is not None:
            self.run.abort.set()

    def check(self):
        if self.sha and time.monotonic() >= self.deadline:
            self.cancel("页面心跳超时")
        if self.cancelled.is_set():
            raise RuntimeError(self.reason)

    def attach(self, run):
        self.run = run
        self.check()

    def progress(self, **data):
        self.details = {**self.details, **data}

    def status(self):
        result = self.details.copy()
        run = self.run
        if run:
            result.update(
                phase=run.phase,
                index=run.index,
                count=len(run.rows),
                speed_l=getattr(run, "speed_l", None),
                acc_l=getattr(run, "acc_l", None),
                rate_feedback=getattr(run, "rate_feedback", []),
                motion_completed=getattr(run, "report", {}).get("motion_completed", False) is True,
            )
            result["rows"] = measurements(run.rows.copy())
        return result


def measurements(rows):
    result = []
    for r in rows:
        key = "measured_tcp_m" if "measured_tcp_m" in r else "uncompressed_tcp_m"
        result.append(
            dict(
                index=r["index"],
                delta=[
                    round((v - w) * 1000, 3) for v, w in zip(r[key], r["nominal_m"], strict=True)
                ],
            )
        )
    return result


class Console:
    def __init__(self, backend, station):
        self.backend = backend
        self.viewer = None
        self.station = station
        self.lock = threading.Lock()
        self.thread = None
        self.closed = False
        self.job = Job()
        self.draft = None
        defaults = recipe(getattr(backend, "defaults", DEFAULTS))
        self.info = dict(status="idle", error="", config=defaults)
        try:
            active = backend.active()
            if active:
                self.info["config"] = dict(defaults, setup=active["setup_id"])
            self.info["active"] = active
        except (ValueError, OSError, KeyError) as e:
            self.info["error"] = str(e)

    def state(self):
        with self.lock:
            if (
                self.info["status"] == "ready"
                and time.time() - self.draft.plan["created_unix"] > 600
            ):
                self.info.update(status="expired", error="预览已超过 10 分钟，请重新识别")
            return dict(
                self.info,
                station=self.station,
                mode=self.backend.mode,
                phases={k: v[0] for k, v in PHASES.items()},
                progress=self.job.status(),
            )

    def stop(self):
        with self.lock:
            if self.info["status"] in ("previewing", "executing", "stopping", "checking_stop"):
                self.job.cancel("已请求停止")
                self.info.update(status="stopping")
            elif self.info["status"] == "ready":
                self.info.update(status="cancelled")
            return {"status": self.info["status"]}

    def close(self):
        with self.lock:
            self.closed = True
        self.stop()
        if self.thread:
            self.thread.join()

    def post(self, path, payload):
        if path == "/api/verify/stop":
            return self.stop()
        if path == "/api/verify/pattern_preview":
            from ..calibration.patterns import pattern_preview

            return pattern_preview(getattr(self.backend, "toolkit", None), payload)
        if path == "/api/verify/rates":
            from robot_runtime_common.calibration_catalog import identifier

            with self.lock:
                if (
                    self.closed
                    or self.backend.mode != "hardware"
                    or self.info["status"]
                    in ("previewing", "executing", "stopping", "checking_stop")
                ):
                    raise RuntimeError("仅在真机验证空闲时检查速度与加速度")
            # Never hold the stop/heartbeat lock across a ROS round trip.
            return self.backend.inspect_rates(identifier(payload.get("robot")))
        with self.lock:
            if self.closed:
                raise RuntimeError("节点正在退出")
            status = self.info["status"]
            if path == "/api/verify/heartbeat":
                if status != "executing" or payload.get("token") != self.job.token:
                    raise ValueError("执行会话已失效")
                self.job.check()
                self.job.deadline = time.monotonic() + 1.5
                self.job.connected.set()
                return {"ok": True}
            if status in ("previewing", "executing", "stopping", "checking_stop"):
                raise RuntimeError("任务进行中")
            data = recipe(payload.get("config"))
            if path == "/api/verify/acknowledge":
                sha = payload.get("interruption")
                if (
                    self.backend.mode != "hardware"
                    or payload.get("confirmed") is not True
                    or not isinstance(sha, str)
                    or len(sha) != 64
                ):
                    raise ValueError("请核对中断记录和现场状态")
                self.draft = None
                self.info = dict(
                    status="checking_stop", config=data, error="", active=self.info.get("active")
                )
                self.job = Job()
                self.job.recovery = sha
                self.job.confirmed = payload["confirmed"]
            elif path == "/api/verify/preview":
                self.draft = None
                self.info = dict(
                    status="previewing", error="", config=data, active=self.info.get("active")
                )
                self.job = Job()
            elif path == "/api/verify/execute":
                if (
                    status != "ready"
                    or payload.get("confirmed") is not True
                    or data != self.info["config"]
                    or payload.get("sha") != self.info["sha"]
                    or not 0 <= time.time() - self.draft.plan["created_unix"] <= 600
                    or self.draft.plan["blockers"]
                ):
                    raise ValueError("请重新预览并核对路线、速度、加速度和工作区")
                self.info.update(status="executing")
                self.job = Job(self.info["sha"])
            else:
                raise ValueError("未知操作")
            self.thread = threading.Thread(target=self._work, args=(self.job, data))
            self.thread.start()
            return dict(status=self.info["status"], token=self.job.token if self.job.sha else None)

    def _work(self, job, data):
        try:
            job.check()
            if job.recovery:
                self.backend.acknowledge(data, job.recovery, job)
                with self.lock:
                    self.info.update(status="reviewed_stop")
            elif not job.sha:
                draft = self.backend.preview(data, job)
                public = draft.public()
                updates = dict(
                    status="blocked" if public["blockers"] else "ready",
                    preview=public,
                    sha=digest(draft.plan),
                    active=self.backend.active(),
                )
                with self.lock:
                    job.check()
                    self.draft = draft
                    self.info.update(updates)
            else:
                # A lost HTTP reply must not start a task without a live owner.
                while not job.connected.wait(0.05):
                    job.check()
                job.check()
                result = self.backend.execute(data, self.draft, job)
                with self.lock:
                    job.check()
                    simulated = self.backend.mode == "sim"
                    if not simulated and (
                        result.get("stop_confirmed") is not True
                        or result.get("status") != "completed"
                        or result.get("plan_sha256") != job.sha
                        or result.get("position_verified") is not True
                        or len(result["completed"]) != len(self.info["preview"]["points"])
                    ):
                        raise RuntimeError("验证记录或停止确认不完整")
                    self.info.update(
                        status="rehearsed" if simulated else "completed",
                        contact_verified=not simulated and result.get("contact_verified") is True,
                    )
        except Exception as exc:
            with self.lock:
                self.info.update(
                    status="interrupted" if job.cancelled.is_set() else "failed",
                    error=job.reason or str(exc) or type(exc).__name__,
                )

    def get(self, path):
        from ..calibration.patterns import pattern_resource

        resource = pattern_resource(getattr(self.backend, "toolkit", None), path)
        if resource is not None:
            return resource
        if path == "/api/verify/state":
            return 200, json.dumps(self.state(), allow_nan=False).encode(), "application/json"
        if path == "/views.js":
            return 200, files(__package__).joinpath("views.js").read_bytes(), "text/javascript"
        if path in ("/verify", "/verify.js", "/verify.css"):
            name, content = {
                "/verify": ("verify.html", "text/html; charset=utf-8"),
                "/verify.js": ("verify.js", "text/javascript; charset=utf-8"),
                "/verify.css": ("verify.css", "text/css; charset=utf-8"),
            }[path]
            return 200, files(__package__).joinpath(name).read_bytes(), content
        with self.lock:
            draft = self.draft
        if draft and path == "/pattern.json" and draft.plan["board"].get("pattern"):
            return 200, json.dumps(draft.plan["board"]["pattern"]).encode(), "application/json"
        if draft and path in ("/route.jpg", "/overview.jpg", "/wrist.png", "/corners.csv"):
            file = draft.folder / path[1:]
            if file.is_file():
                return (
                    200,
                    file.read_bytes(),
                    {".jpg": "image/jpeg", ".png": "image/png", ".csv": "text/csv"}[file.suffix],
                )
        if self.viewer:
            return self.viewer.read(path)
        from .viewer import simulation_asset

        return simulation_asset(path, getattr(self.backend, "viewer_assets", {}))
