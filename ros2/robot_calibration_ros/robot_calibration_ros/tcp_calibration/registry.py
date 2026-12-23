"""Explicit TCP validation workflow over a deployment-supplied tool registry."""

import copy
import time
from importlib.resources import files

from robot_application_toolkit.console_control import fresh_state
from robot_application_toolkit.ros_state import RosRobotClient
from robot_application_toolkit.tcp_configuration import (
    definition,
    model_binding,
    require_stationary,
)

from robot_calibration_ros.tcp_calibration.console import TcpConsole
from robot_calibration_ros.tcp_motion import TcpMotion


class RegistryTcpConsole(TcpConsole):
    def __init__(self, *, registry, robot_ids, digest, **kwargs):
        super().__init__(**kwargs)
        self.robot_ids = frozenset(robot_ids)
        self.registry = registry
        self.digest = digest
        self.workflow = None

    def connect(self, robot_id):
        if self.workflow:
            if self.workflow.running or self.workflow.control.session:
                raise ValueError("请先停止当前 TCP 验证控制会话")
            self.workflow.close()
            self.workflow = None
        if robot_id not in self.robot_ids:
            raise ValueError("请先将该机器人加入工位配置")
        return super().connect(robot_id)

    def _motion(self):
        if self.scara:
            raise ValueError("SCARA 对针只读；请在原控制台选用工具和控制机器人")
        self._feedback()
        if self.workflow is None:
            client = RosRobotClient.from_device(
                self.catalog()[self.robot_id], mode=self.mode, timeout=3
            )
            self.workflow = TcpMotion(
                client,
                self.mode,
                self.store.root / "validation_runs" / self.robot_id,
                self._feedback,
            )
        return self.workflow

    def state(self, details=True):
        result = super().state(details=details)
        result["motion_authorized"] = bool(
            self.workflow and self.workflow.control.snapshot()["active"]
        )
        if details:
            registry = self.registry.read()
            result["station_tcp"] = dict(
                revision=registry["revision"],
                robot=registry[self.mode].get(self.robot_id),
                workflow=self.workflow.snapshot() if self.workflow else None,
            )
        return result

    def post(self, path, payload):
        # Stop and heartbeat must never wait behind a long read-only preview request.
        if path == "/api/tcp/control_heartbeat":
            self._motion().control.heartbeat(payload["control_session"])
            return {"ok": True}
        if path == "/api/tcp/control_stop":
            if self.workflow:
                self.workflow.control.stop("用户停止了 TCP 验证")
            return {"stopped": True, "motion_resumed": False}
        return super().post(path, payload)

    def _post(self, action, payload):
        if action == "registry_save":
            value = self._current(payload)
            solution = self.store.solution(value["id"])
            if not solution or payload.get("accepted") is not True:
                raise ValueError("先求解并确认接受位置误差与所选工具方向")
            state = self._feedback()
            self.store.check_context(value, state, self.binding)
            identity = model_binding(self.information[self.robot_id])
            if value.get("station_model_binding") != identity:
                raise ValueError("会话缺少当前模型身份，请在工位入口建立新标定会话")
            tool = definition(
                dict(
                    position=solution["tcp_position_in_flange_m"],
                    orientation=payload["orientation"],
                    source="station_tcp_calibration",
                )
            )
            if self.scara and any(abs(v) > 1e-7 for v in tool["orientation"][:2]):
                raise ValueError("SCARA 工具方向只支持绕 Z 轴转动")
            evidence = dict(session=value, solution=solution)
            evidence_name = "station_evidence_" + self.digest(evidence) + ".json"
            evidence_file = self.store.directory(value["id"]) / evidence_name
            if not evidence_file.exists():
                from robot_calibration.capture import atomic_json

                atomic_json(evidence_file, evidence)
            entry = dict(
                definition=tool,
                model_binding=identity,
                provenance=dict(
                    session_id=value["id"],
                    solution_id=solution["id"],
                    session_sha256=self.digest(value),
                    solution_sha256=self.digest(solution),
                    evidence_file=value["id"] + "/" + evidence_name,
                    tool_id=value["tool_id"],
                    setup_id=value["setup_id"],
                    fit_rms_m=solution["rms_m"],
                    fit_max_m=solution["max_m"],
                    validation=copy.deepcopy(value.get("validation")),
                    accepted_by_operator=True,
                    accepted_unix=time.time(),
                    orientation_source="operator_defined",
                    orientation_calibrated=False,
                    physical_accuracy_verified=False,
                ),
            )
            return self.registry.save(
                self.robot_id,
                self.mode,
                payload["name"],
                entry,
                mount_frame=identity["tcp_mount_frame"],
                revision=payload["revision"],
                default=payload.get("default") is True,
            )
        if action == "registry_apply":
            if payload.get("installation_confirmed") is not True:
                raise ValueError("请确认 TCP 对应的实际工具与安装状态")
            motion = self._motion()
            if motion.running or motion.control.session or motion.control.fault:
                raise ValueError("先停止并恢复验证控制会话，再选用 TCP")
            name = payload["name"]
            if self.registry.read()["revision"] != payload["revision"]:
                raise ValueError("配置表已改变，请刷新")
            info = motion.client.info()
            tcp = self.registry.configuration(self.robot_id, self.mode, active=name)
            for entry_name in tcp["definitions"]:
                if entry_name != "flange" and self.registry.entry(
                    self.robot_id, self.mode, entry_name
                )["model_binding"] != model_binding(info):
                    raise ValueError("已保存 TCP 的机器人模型不匹配，请重新标定或明确迁移")
            state = fresh_state(motion.client, self.mode)
            require_stationary(state)
            if state["control_lease"]["active"] or state["mode"] not in {"idle", "disabled"}:
                raise ValueError("请退出拖动并释放其它控制入口")
            motion.client.acquire_control(motion.control.owner, ttl_s=3)
            try:
                current = motion.client.query_state()
                require_stationary(current)
                result = motion.client.configure_frames(
                    tcp=tcp, revision=state["frames"]["revision"]
                )
                observed = motion.client.query_state()
                if observed["frames"] != result:
                    raise RuntimeError("TCP 更新确认缺失，请只读核对当前配置")
                motion.plan = None
                return result
            except Exception as exc:
                motion.control.fault = "TCP 更新结果需核对：" + str(exc)
                raise
            finally:
                try:
                    motion.client.release_control()
                except Exception as exc:
                    motion.control.fault = "TCP 控制权释放需核对：" + str(exc)
                    raise
        if action == "cone_preview":
            return self._motion().preview(payload.get("angle_deg", 3), payload.get("samples", 24))
        if action == "control_acquire":
            token = self._motion().control.acquire(
                interlock_confirmed=payload.get("interlock_confirmed")
            )
            return {"control_session": token}
        if action == "control_enable":
            if self._motion().running:
                raise ValueError("验证正在执行")
            return self._motion().control.execute(payload["control_session"], "enable")
        if action == "control_recover":
            if self._motion().running or payload.get("confirmed") is not True:
                raise ValueError("等待停止完成，并确认现场和控制器状态")
            return self._motion().acknowledge()
        if action == "cone_execute":
            return self._motion().execute(
                payload["control_session"],
                payload["plan_id"],
                interlock_confirmed=payload.get("interlock_confirmed"),
            )
        if self.workflow and (self.workflow.running or self.workflow.control.session):
            raise ValueError("先结束验证控制会话，再修改标定会话")
        result = super()._post(action, payload)
        if action == "create":
            result["station_model_binding"] = model_binding(self.information[self.robot_id])
            self.store.save(result)
        return result

    def get(self, path):
        if path == "/station-tcp.js":
            return (
                200,
                files(__package__).joinpath("web/tcp_workflow.js").read_bytes(),
                "text/javascript",
            )
        result = super().get(path)
        if path == "/tcp-calibration" and result:
            code, body, kind = result
            body = body.replace(
                "本页只读取反馈。".encode(),
                '<span id="station-scope">采样只读取反馈。</span>'.encode(),
            )
            body = body.replace(b"</body>", b'<script src="/station-tcp.js"></script></body>')
            return code, body, kind
        return result

    def close(self):
        if self.workflow:
            self.workflow.close()
        super().close()
