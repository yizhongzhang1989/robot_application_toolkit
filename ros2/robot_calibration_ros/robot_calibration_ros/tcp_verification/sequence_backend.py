"""Calibrated feature verification using standard MoveIt Cartesian sequences.

Drivers own IK, joint limits, queueing, ownership and hold/release. This module
only reads project metadata/evidence; all motion uses the standard action.
"""

import hashlib
import json
import os
import time
import uuid
from contextlib import ExitStack, contextmanager
from pathlib import Path
from types import SimpleNamespace

from industry_cv_ros.image_source import RosImageSource
from robot_application_toolkit.moveit_client import MoveItSequenceClient
from robot_application_toolkit.ros_state import RosRobotClient
from robot_application_toolkit.sequence_capabilities import describe_profile, sequence_endpoint
from robot_calibration.capture import atomic_json
from robot_runtime_common.processes import ComponentLock
from robot_runtime_common.tcp_catalog import digest

from . import acquisition as field
from .board import Board
from .geometry import cartesian_route
from .recipe import Preview
from .ros_sequence import compile_sequence, mounting_pose
from .rounded import rounded_route
from .sequence_run import SequenceRun
from .sequence_state import capabilities, healthy, identity, near, stationary, tool_pose


def route(view, pose):
    function = rounded_route if view["path_mode"] == "rounded" else cartesian_route
    return function(view, pose["position"], pose["orientation"])


def review(sealed, sha, current, board):
    if digest(sealed) != sha or not 0 <= time.time() - sealed["created_unix"] <= 600:
        raise ValueError("预览摘要已更改或超过 10 分钟，请重新预览")
    if sealed["blockers"] or current["blockers"]:
        raise ValueError("请先处理所有路径预检问题")
    for key in (
        "schema_version",
        "source_files",
        "mode",
        "station_id",
        "robot_id",
        "camera_id",
        "wrist_id",
        "tool_id",
        "tool",
        "calibration",
        "activation",
        "ros_domain",
        "devices",
        "controller",
        "server",
        "controller_identity",
        "generation",
        "sequence_profile",
    ):
        if sealed[key] != current[key]:
            raise ValueError("预览后配置或控制状态已改变：" + key)
    if not near(current["start"], sealed["start"], sealed["sequence_profile"]["start_tolerances"]):
        raise ValueError("预览后机器人起点已改变")
    if sealed["steps"] != route(sealed["board"], sealed["start_tcp_pose"]):
        raise ValueError("路径与冻结的特征点不一致")
    for key in ("visit_speeds", "visit_accelerations", "point_distance_mm", "path_mode"):
        if sealed["board"][key] != current["board"][key]:
            raise ValueError("预览后路径或倍率发生改变")
    board.check_reviewed(sealed["board"], current["board"])


class SequenceBackend:
    mode = "hardware"

    def __init__(self, source):
        if os.environ.get("ROS_LOCALHOST_ONLY") != "1" or not os.environ.get("ROS_DOMAIN_ID"):
            raise ValueError("请指定现场 ROS_DOMAIN_ID 并设置 ROS_LOCALHOST_ONLY=1")
        self.source, self.station, self.catalog = source, source.station, source.catalog
        self.root, self.toolkit, self.defaults = source.root, source.toolkit, source.defaults

    def active(self):
        return self.catalog.status()["active"]

    def viewer(self, node):
        from .viewer import VerificationViewer

        return VerificationViewer(node, self)

    def inspect_rates(self, robot):
        namespace = self.source.bindings().get(robot)
        if not namespace:
            raise ValueError("机器人未绑定执行控制器")
        with RosRobotClient(namespace=namespace) as client:
            info = client.info()
        if info.get("backend") != "hardware":
            raise ValueError("所选机器人并非真机控制器")
        profile, rates = capabilities(info)
        return dict(
            robot=robot,
            instance=info["instance_id"],
            path=rates,
            sequence=profile,
            capabilities=describe_profile(profile),
        )

    def marker(self, namespace):
        # Retain the existing marker name so migration cannot hide interruptions.
        return self.root / ("scara-touch-" + digest(namespace)[:16] + ".pending.json")

    def interrupted(self, robot, namespace):
        marker = self.marker(namespace)
        if not marker.exists():
            return None
        pending = json.loads(marker.read_text())
        if pending["robot_id"] != robot or pending["controller"] != namespace:
            raise ValueError("中断记录与当前机器人绑定不一致")
        folder = Path(pending["run"]).resolve()
        if not folder.is_relative_to((self.root / "runs").resolve()):
            raise ValueError("需在原执行入口核对外部运行目录的中断记录")
        path = folder / "result.json"
        record = json.loads(path.read_text()) if path.is_file() else {}
        if record and record.get("plan_sha256") != pending["plan_sha256"]:
            raise ValueError("中断记录摘要不匹配")
        return dict(
            sha=pending["plan_sha256"],
            run=folder.name,
            count=len(record.get("completed", [])),
            total=record.get("points_per_round"),
            error=record.get("monitor_error") or record.get("error"),
            released=record.get("stop_confirmed") is True,
            index=record.get("index"),
            phase=record.get("phase"),
            tcp=record.get("final_tcp_m"),
        )

    def acknowledge(self, data, sha, job):
        namespace = self.source.bindings()[data["robot"]]
        with ExitStack() as stack:
            lock = ComponentLock("scara-board-touch:" + namespace)
            stack.callback(lock.close)
            pending = self.interrupted(data["robot"], namespace)
            if not pending or pending["sha"] != sha or not job.confirmed:
                raise ValueError("中断记录改变或尚未确认现场状态")
            client = stack.enter_context(RosRobotClient(namespace=namespace))
            profile, _ = capabilities(client.info())
            state = stationary(client, profile, job, require_enabled=False)
            healthy(state, idle=True, released=True)
            folder = self.root / "runs" / pending["run"]
            plan = json.loads((folder / "reviewed-plan.json").read_text())
            if plan.get("schema_version") != 8 or identity(state) != plan["controller_identity"]:
                raise ValueError("实例已改变或为旧适配器中断记录，需先通过原控制台恢复并核对")
            atomic_json(folder / "acknowledged.json", dict(time=time.time(), state=state, sha=sha))
            job.check()
            self.marker(namespace).unlink()

    def directory(self):
        folder = self.root / "runs" / ("verify_" + uuid.uuid4().hex)
        folder.mkdir(parents=True)
        return folder

    @contextmanager
    def session(self, data, folder, job, *, reviewed=None):
        args = SimpleNamespace(**data, version=None, position_only=True)
        namespace = self.source.bindings().get(args.robot)
        if not namespace:
            raise ValueError("未绑定所选机器人")
        paths = self.source.watch_paths()
        frozen = [p.read_bytes() for p in paths]
        bundle, entry, issues = self.source.calibration(args)
        board = Board(self.toolkit, bundle, args.camera, args.robot, pattern=args.pattern)
        marker = self.marker(namespace)
        ids = dict(top=args.camera, wrist=args.wrist)
        if overview := self.source.config.get("overview_camera"):
            ids["overview"] = overview
        with ExitStack() as stack:
            lock = ComponentLock("scara-board-touch:" + namespace)
            stack.callback(lock.close)
            if marker.exists() and job.sha:
                raise RuntimeError("上次运行中断，需先核对停点和控制权")
            read = stack.enter_context(
                field.discovery(self.station, [args.robot, *set(ids.values())])
            )
            devices = read()
            if devices[args.robot]["topics"]["state"]["name"] != namespace + "/state":
                raise ValueError("设备声明与已绑定控制器命名空间不符")
            client = stack.enter_context(RosRobotClient(namespace=namespace, timeout=2))
            info = client.info()
            if info.get("backend") != "hardware":
                raise ValueError("真机验证不能使用模拟控制器")
            profile, rates = capabilities(info)
            state = stationary(client, profile, job)
            if (
                state["instance_id"] != info["instance_id"]
                or state["frames"].get("model_sha256")
                != entry["model_binding"]["model_geometry_sha256"]
                or state["joint_names"] != entry["model_binding"]["joint_names"]
            ):
                raise ValueError("标定模型、关节身份或机器人实例不一致")
            if self.source.tools.read()["hardware"][args.robot]["mount_frame"] != profile["link"]:
                raise ValueError("已标定工具的安装 frame 与所选控制器不匹配")
            mount, pose = tool_pose(state, entry["definition"], profile)
            action = MoveItSequenceClient(
                client._node,
                planning_service=sequence_endpoint(namespace, profile["planning_service"]),
                sequence_action=sequence_endpoint(namespace, profile["sequence_action"]),
            )
            stack.callback(action.close)
            if not action.ready(3):
                raise RuntimeError("标准 MoveIt sequence 服务不可用")
            cameras = {}
            for key, identifier in ids.items():
                topics = devices[identifier]["topics"]
                cameras[key] = stack.enter_context(
                    RosImageSource(
                        topics["image"]["name"],
                        topics["health"]["name"],
                        mode="hardware",
                    )
                )
            frames = field.sample(cameras["top"], 5)
            view = board.freeze(frames)
            view.update(
                visit_speeds=args.speeds,
                visit_accelerations=args.accelerations,
                point_distance_mm=args.point_distance_mm,
                path_mode=args.path_mode,
            )
            for frame in frames:
                field.save_image(folder / f"top-{frame.sequence}.png", frame.image)
            for key, camera in cameras.items():
                if key != "top":
                    field.save_image(folder / (key + ".jpg"), field.sample(camera)[0].image)
            origin = stationary(client, profile, job)
            if (
                identity(origin) != identity(state)
                or not near(origin["positions"], state["positions"], profile["start_tolerances"])
                or origin.get("command_generation") != state.get("command_generation")
                or field.binding(read()) != field.binding(devices)
            ):
                raise RuntimeError("采集期间机器人、起点或设备发生变化")
            mount, pose = tool_pose(origin, entry["definition"], profile)
            if reviewed is None:
                steps = route(view, pose)
                sequence_start, sequence_mount = origin["positions"], mount
            else:
                board.check_reviewed(reviewed["board"], view)
                steps = reviewed["steps"]
                # Re-observe the real start for review, but submit the same
                # frozen geometric start. Encoder noise must not deform the
                # initial arc or change its constant orientation on recheck.
                sequence_start = reviewed["start"]
                sequence_mount = mounting_pose(reviewed["start_tcp_pose"], entry["definition"])
            compiled = compile_sequence(
                profile,
                origin["joint_names"],
                sequence_start,
                sequence_mount,
                entry["definition"],
                steps,
            )
            response = action.preview(compiled.request.message(), timeout=15)
            if response.error_code.val != 1:
                issues.append("标准路径预检失败：" + action.preview_failure(response))
            if marker.exists():
                issues.append("上次验证已中断，请先核对停点与释放状态")
            job.check()
            if frozen != [p.read_bytes() for p in self.source.watch_paths()]:
                raise RuntimeError("配置或标定文件在预检期间改变")
            plan = dict(
                schema_version=8,
                mode="hardware",
                station_id=self.station,
                robot_id=args.robot,
                camera_id=args.camera,
                wrist_id=args.wrist,
                tool_id=args.tool,
                source_files=[hashlib.sha256(v).hexdigest() for v in frozen],
                tool=entry,
                calibration=bundle["manifest"],
                activation=bundle.get("activation"),
                ros_domain=int(os.environ["ROS_DOMAIN_ID"]),
                devices=field.binding(devices),
                controller=namespace,
                server=client.server_instance,
                controller_identity=identity(origin),
                generation=origin.get("command_generation"),
                start=origin["positions"],
                start_tcp_m=pose["position"],
                start_tcp_pose=pose,
                sequence_profile=profile,
                board=view,
                steps=steps,
                blockers=issues,
                created_unix=time.time(),
                collision_checked=False,
                physical_corner_centering_verified=False,
                image_sha256={
                    p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                    for p in folder.iterdir()
                    if p.suffix in (".jpg", ".png")
                },
            )
            if reviewed is not None:
                plan["reviewed_plan_sha256"] = digest(reviewed)
            field.plan_files(folder, plan, frames)

            def bound():
                job.check()
                return field.binding(read()) == plan["devices"] and frozen == [
                    p.read_bytes() for p in self.source.watch_paths()
                ]

            yield (
                Preview(plan, folder, rates["limits"], rates["acceleration_limits"]),
                compiled,
                board,
                client,
                action,
                cameras,
                marker,
                bound,
            )

    def preview(self, data, job):
        with self.session(data, self.directory(), job) as (draft, *_):
            return draft

    def execute(self, data, preview, job):
        folder = self.directory()
        job.progress(run=folder.name, phase="preflight")
        sealed = json.loads((preview.folder / "plan.json").read_text())
        with self.session(data, folder, job, reviewed=sealed) as (
            current,
            compiled,
            board,
            client,
            action,
            cameras,
            marker,
            bound,
        ):
            review(sealed, job.sha, current.plan, board)
            for name, checksum in sealed["image_sha256"].items():
                if (
                    Path(name).name != name
                    or hashlib.sha256((preview.folder / name).read_bytes()).hexdigest() != checksum
                ):
                    raise ValueError("预览图像已改变")
            run = SequenceRun(sealed, compiled, client, action, cameras, board, folder, bound)
            job.check()
            with (preview.folder / "plan.used").open("x") as file:
                file.write(folder.name)
            atomic_json(folder / "reviewed-plan.json", sealed)
            atomic_json(
                marker,
                dict(
                    plan_sha256=job.sha,
                    controller=sealed["controller"],
                    robot_id=data["robot"],
                    run=str(folder.resolve()),
                    time=time.time(),
                ),
            )
            try:
                job.attach(run)
                result = run.run()
                marker.unlink()
                return result
            finally:
                job.progress(
                    stop_confirmed=run.report.get("stop_confirmed", False),
                    pending=marker.exists(),
                    run=folder.name,
                )
