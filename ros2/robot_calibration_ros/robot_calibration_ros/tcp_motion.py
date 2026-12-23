"""Explicit, browser-supervised fixed-pivot validation over the common robot API."""

import copy
import json
import math
import threading
import time
import uuid
from pathlib import Path

import numpy as np
from robot_application_toolkit.console_control import ConsoleControl, fresh_state
from robot_application_toolkit.tcp_configuration import model_binding, require_stationary
from scipy.spatial.transform import Rotation


def cone_poses(pose, angle_deg, samples=24):
    if (
        type(angle_deg) not in (int, float)
        or not math.isfinite(angle_deg)
        or not 0 < angle_deg <= 10
    ):
        raise ValueError("锥面半角必须在 (0, 10] 度内")
    if type(samples) is not int or not 12 <= samples <= 72:
        raise ValueError("锥面分段数必须在 12..72 内")
    from robot_application_toolkit.tcp_calibration import pose_matrix

    initial = Rotation.from_matrix(pose_matrix(pose)[:3, :3])
    tilt = Rotation.from_euler("y", angle_deg, degrees=True)
    result = []
    for phi in np.linspace(0, 2 * np.pi, samples + 1):
        z = Rotation.from_rotvec([0, 0, phi])
        rotation = initial * z * tilt * z.inv()
        result.append(
            dict(position=list(pose["position"]), orientation=rotation.as_quat().tolist())
        )
    result.append(copy.deepcopy(pose))
    return result


class TcpMotion:
    def __init__(self, client, mode, directory, source_check):
        self.client, self.mode = client, mode
        self.directory, self.source_check = Path(directory), source_check
        self.control = ConsoleControl(client, mode)
        self.plan = None
        self.run = None
        self.thread = None
        self.lock = threading.RLock()
        self.unfinished = []
        for path in self.directory.glob("*/run.json"):
            record = json.loads(path.read_text())
            if (
                record.get("status") in {"running", "stopping", "failed"}
                and not path.with_name("recovery.json").exists()
            ):
                self.unfinished.append(path)
        if self.unfinished:
            self.control.fault = "发现未恢复的失败或未终结验证记录；请检查现场和控制器后显式恢复"

    @property
    def running(self):
        return self.thread is not None and self.thread.is_alive()

    def snapshot(self):
        with self.lock:
            run = copy.deepcopy(self.run)
            if run:
                run.pop("observations", None)
            return dict(control=self.control.snapshot(), plan=copy.deepcopy(self.plan), run=run)

    def preview(self, angle_deg, samples):
        if self.running or self.control.session or self.control.fault:
            raise RuntimeError("先结束控制会话，再重新预览")
        self.source_check()
        state = fresh_state(self.client, self.mode)
        require_stationary(state)
        info = self.client.info()
        if "cartesian_path_preview" not in info.get("capabilities", []):
            raise ValueError("该控制器未提供完整路径预检，不能执行锥面验证")
        poses = cone_poses(state["tcp_pose"], angle_deg, samples)
        result = self.client.preview_cartesian_path(poses)
        if (
            result["frames"] != state["frames"]
            or np.max(np.abs(np.asarray(result["start_positions"]) - state["positions"])) > 0.005
        ):
            raise RuntimeError("预览期间起点或 TCP 改变，请重新预览")
        if result["duration"] > 150:
            raise ValueError("预计运动超过 150 秒，请减小角度")
        self.plan = dict(
            id=uuid.uuid4().hex,
            created_unix=time.time(),
            angle_deg=angle_deg,
            poses=poses,
            speed=0.005,
            angular_speed=0.05,
            **result,
        )
        return copy.deepcopy(self.plan)

    def execute(self, session, plan_id, *, interlock_confirmed):
        if interlock_confirmed is not True:
            raise ValueError("请确认机械臂完整扫掠空间、工具安装和观察条件")
        with self.lock:
            if self.running or not self.plan or self.plan["id"] != plan_id:
                raise ValueError("没有匹配的待执行预览")
            plan = copy.deepcopy(self.plan)
            if time.time() - plan["created_unix"] > 300:
                raise ValueError("预览已过期，请重新预览")
            self.source_check()
            state = self.control.check(session, enabled=True, idle=True)
            if (
                state["frames"] != plan["frames"]
                or model_binding(self.client.info()) != plan["model_binding"]
                or np.max(np.abs(np.asarray(state["positions"]) - plan["start_positions"])) > 0.005
            ):
                raise ValueError("起点、TCP 或模型已改变，请结束控制后重新预览")
            run_id = "cone_" + uuid.uuid4().hex
            self.run = dict(
                id=run_id,
                status="running",
                plan=plan,
                completed_segments=0,
                observations=[],
                physical_accuracy_verified=False,
                error=None,
            )
            try:
                self._save()
            except Exception as exc:
                self.run.update(status="failed", error="验证启动记录写入失败：" + str(exc))
                self.control.stop(self.run["error"])
                self.plan = None
                raise
            self.plan = None  # A plan is consumed even if submission outcome is unknown.
            self.thread = threading.Thread(target=self._execute, args=(session, plan), daemon=True)
            self.thread.start()
            return dict(id=run_id, status="running")

    def _save(self):
        directory = self.directory / self.run["id"]
        directory.mkdir(parents=True, exist_ok=True)
        temporary = directory / "run.tmp"
        temporary.write_text(json.dumps(self.run, ensure_ascii=False, allow_nan=False, indent=2))
        temporary.replace(directory / "run.json")

    def _execute(self, session, plan):
        error = None
        try:
            for index, pose in enumerate(plan["poses"]):
                self.source_check()
                # The command mutex prevents parallel UI enable/motion requests.
                with self.control.commands:
                    self.control.check(session, enabled=True, idle=True)
                    motion = self.client.movel(
                        pose,
                        duration=plan["segments"][index]["duration"],
                        speed=plan["speed"],
                        angular_speed=plan["angular_speed"],
                        frame="base",
                    )
                deadline = time.monotonic() + min(60, float(motion["duration"]) + 15)
                while True:
                    self.source_check()
                    state = self.control.check(session)
                    with self.lock:
                        self.run["observations"].append(
                            dict(
                                timestamp=state["timestamp"],
                                positions=state["positions"],
                                tcp_pose=state["tcp_pose"],
                                motion=copy.deepcopy(state["motion"]),
                            )
                        )
                    # The command response can precede its first state-topic packet.
                    # Keep waiting for this motion's ID instead of treating null as a fault.
                    status = state.get("motion") or {}
                    if status.get("id") == motion["id"]:
                        if status.get("status") == "succeeded":
                            break
                        if status.get("status") not in {"running", "queued"}:
                            raise RuntimeError("控制器运动未成功：" + str(status))
                    if time.monotonic() >= deadline:
                        raise TimeoutError("等待运动完成超时；不重发运动")
                    time.sleep(0.05)
                with self.lock:
                    self.run["completed_segments"] = index + 1
                    self._save()
        except Exception as exc:
            error = str(exc)
        finally:
            try:
                with self.lock:
                    self.run["status"] = "stopping"
                    self.run["error"] = error
                    self._save()
            except Exception as exc:
                error = (error + "; " if error else "") + "验证记录写入失败：" + str(exc)
            finally:
                # Disk errors must never prevent revoking the motion lease.
                self.control.stop(error)
            with self.lock:
                fault = self.control.snapshot()["fault"]
                self.run["error"] = fault or error
                self.run["status"] = "failed" if fault or error else "succeeded"
                self.run["finished_unix"] = time.time()
                try:
                    self._save()
                except Exception as exc:
                    self.control.fault = "验证终态写入失败：" + str(exc)
                    self.run.update(status="failed", error=self.control.fault)

    def close(self):
        self.control.close()
        if self.thread:
            self.thread.join(timeout=3)
        self.client.close()

    def acknowledge(self):
        result = self.control.acknowledge()
        try:
            self._record_recovery()
        except Exception as exc:
            self.control.fault = "恢复记录写入失败：" + str(exc)
            raise
        self.unfinished.clear()
        return result

    def _record_recovery(self):
        for path in self.directory.glob("*/run.json"):
            if (
                json.loads(path.read_text()).get("status") not in {"running", "stopping", "failed"}
                or path.with_name("recovery.json").exists()
            ):
                continue
            path.with_name("recovery.json").write_text(
                json.dumps(
                    dict(
                        confirmed_unix=time.time(),
                        previous_status=json.loads(path.read_text())["status"],
                        motion_resumed=False,
                        physical_accuracy_verified=False,
                    )
                )
            )
