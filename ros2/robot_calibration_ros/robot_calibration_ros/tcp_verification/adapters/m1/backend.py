#!/usr/bin/env python3
"""M1 Pro execution adapter for portable TCP feature verification."""

import hashlib
import json
import os
import time
import uuid
from contextlib import ExitStack, contextmanager
from pathlib import Path
from types import SimpleNamespace

from dobot_control import model
from dobot_control.client import M1RosClient
from industry_cv_ros.image_source import RosImageSource
from robot_calibration.capture import atomic_json
from robot_runtime_common.processes import ComponentLock
from robot_runtime_common.tcp_catalog import digest

from robot_calibration_ros.calibration.scara import M1FeedbackReader
from robot_calibration_ros.point_capture import identity
from robot_calibration_ros.tcp_verification.adapters.m1.feedback import (
    FeedbackMonitor,
    PreflightFeedback,
)
from robot_calibration_ros.tcp_verification.adapters.m1.scara_probe import (
    Run,
    preview_visit_path,
    review,
)
from robot_calibration_ros.tcp_verification.recipe import PHASES, Preview, rate_profile

from ... import acquisition as field
from ...board import Board
from .recovery import acknowledge
from .scara_board import route, tip_position


class VerificationRun(Run):
    """Expose only native, matched MovL feedback, including the last leg."""

    speed_l = acc_l = None

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.monitor = FeedbackMonitor()

    def monitor_state(self):
        return self.monitor.read(
            self.client, self.plan["controller_identity"], self.freeze_faults, self.position_only
        )

    def persist(self):
        if self.stopped.is_set():
            self.report.update(
                feedback_refreshes=self.monitor.refreshes, last_feedback=list(self.monitor.recent)
            )
        super().persist()

    def event(self, kind, **data):
        super().event(kind, **data)
        if kind not in ("terminal", "waypoint"):
            return
        motion = data["sample"] if kind == "waypoint" else data["result"].get("motion")
        observed = (motion or {}).get("measured_speeds") or {}
        native = (
            observed.get("source") == "30004"
            and (observed.get("override_seen") is True or observed.get("override_seen") == [100])
            and type(observed.get("samples")) is int
            and observed["samples"] > 0
        )
        for name in ("speed_l", "acc_l"):
            value = observed.get(name)
            if isinstance(value, list):
                # Native curves keep every observed ratio. Show a scalar only
                # when the measured geometry window is unambiguous.
                value = value[0] if len(value) == 1 else None
            setattr(
                self, name, value if native and type(value) is int and 1 <= value <= 100 else None
            )


class M1Backend:
    mode = "hardware"

    def __init__(self, source):
        if os.environ.get("ROS_LOCALHOST_ONLY") != "1" or not os.environ.get("ROS_DOMAIN_ID"):
            raise ValueError("请指定现场 ROS_DOMAIN_ID 并设置 ROS_LOCALHOST_ONLY=1")
        self.source = source
        self.station = source.station
        self.catalog = source.catalog
        self.root = source.root
        self.toolkit = source.toolkit
        self.defaults = source.defaults

    def active(self):
        return self.catalog.status()["active"]

    def viewer(self, node):
        from ...viewer import VerificationViewer

        return VerificationViewer(node, self)

    def inspect_rates(self, robot):
        """Read the bound controller's capabilities without taking control or opening cameras."""
        ns = self.source.bindings().get(robot)
        if not ns:
            raise ValueError("机器人未绑定执行控制器")
        with M1RosClient(namespace=ns, timeout=1.5) as client:
            info = client.info()
        if info.get("backend") != "hardware" or info.get("kinematics") != "m1pro_scara":
            raise ValueError("不是已绑定的 M1 Pro 真机控制器")
        capabilities = info.get("capabilities", [])
        return dict(
            robot=robot,
            instance=info["instance_id"],
            path=rate_profile(info) if "linear_path" in capabilities else None,
        )

    def marker(self, ns):
        return self.root / ("scara-touch-" + digest(ns)[:16] + ".pending.json")

    def interrupted(self, robot, ns):
        marker = self.marker(ns)
        if not marker.exists():
            return None
        pending = json.loads(marker.read_text())
        if pending["robot_id"] != robot or pending["controller"] != ns:
            raise ValueError("中断记录与机器人绑定不一致")
        folder = Path(pending["run"]).resolve()
        if not folder.is_relative_to((self.root / "runs").resolve()):
            raise ValueError("请在原实验入口核对外部运行目录的中断记录")
        result = folder / "result.json"
        record = json.loads(result.read_text()) if result.is_file() else {}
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
        ns = self.source.bindings()[data["robot"]]
        with ExitStack() as stack:
            lock = ComponentLock("scara-board-touch:" + ns)
            stack.callback(lock.close)
            pending = self.interrupted(data["robot"], ns)
            if not pending or pending["sha"] != sha:
                raise ValueError("中断记录已更改，请重新核对")
            client = stack.enter_context(M1RosClient(namespace=ns, timeout=3))
            client.info()
            job.check()
            acknowledge(
                self.marker(ns),
                SimpleNamespace(
                    robot=data["robot"],
                    workspace_confirmed=job.confirmed,
                    acknowledge_interruption=sha,
                ),
                client,
                M1FeedbackReader(client),
                self.directory(),
                ns,
            )

    @contextmanager
    def session(self, data, folder, job, *, reviewed=None):
        # Reuse the continuous-path executor; there is no spring probing mode
        # in this dashboard. The signed distance belongs to the frozen geometry.
        args = SimpleNamespace(**data, version=None, position_only=True)
        source_files = [
            hashlib.sha256(p.read_bytes()).hexdigest() for p in self.source.watch_paths()
        ]
        station = self.station
        ns = self.source.bindings().get(args.robot)
        if not ns:
            raise ValueError("未绑定这台机器人的标定控制服务")
        bundle, entry, issues = self.source.calibration(args)
        tool = entry["definition"]["position"]
        board = Board(self.toolkit, bundle, args.camera, args.robot, pattern=args.pattern)
        marker = self.marker(ns)
        with ExitStack() as stack:
            lock = ComponentLock("scara-board-touch:" + ns)
            stack.callback(lock.close)
            pending = marker.exists()
            if pending and job.sha:
                raise RuntimeError("上次运行中断，需先核对停点和控制权")
            job.check()
            read = stack.enter_context(
                field.discovery(station, [args.robot, args.camera, args.wrist])
            )
            devices = read()
            if devices[args.robot]["topics"]["state"]["name"] != ns + "/state":
                raise RuntimeError("设备声明与控制器命名空间不符")

            def camera(key):
                topics = devices[key]["topics"]
                return stack.enter_context(
                    RosImageSource(
                        topics["image"]["name"], topics["health"]["name"], mode="hardware"
                    )
                )

            client = stack.enter_context(M1RosClient(namespace=ns, timeout=3))
            info = client.info()
            reader = PreflightFeedback(client, job)
            state = reader.idle()
            if (
                info.get("kinematics") != "m1pro_scara"
                or info["instance_id"] != state["instance_id"]
                or not {"point_motion", "shared_commands", "tcp_linear"}
                <= set(info["capabilities"])
                or state["frames"]["model_sha256"]
                != entry["model_binding"]["model_geometry_sha256"]
                or state["joint_names"] != entry["model_binding"]["joint_names"]
                or state["frames"]["tool"] != {"position": [0, 0, 0], "orientation": [0, 0, 0, 1]}
            ):
                raise RuntimeError("请核对已标定的 M1 Pro、模型及原生法兰反馈")
            rates = rate_profile(info)
            limits = rates["limits"]
            acceleration_limits = rates["acceleration_limits"]
            if not acceleration_limits:
                issues.append("控制器未声明可设置 AccL，请更新控制器")
            if "linear_path" not in info["capabilities"]:
                issues.append("控制器未提供连续路径")
            job.check()
            wrist = camera(args.wrist)
            top = camera(args.camera)
            usb = stack.enter_context(self.source.overview())
            field.stationary(reader)
            frames = field.sample(top, 5)
            view = board.freeze(frames)
            view["visit_speeds"] = args.speeds
            view["visit_accelerations"] = args.accelerations
            view["point_distance_mm"] = args.point_distance_mm
            view["path_mode"] = args.path_mode
            if args.path_mode == "rounded" and "native_curve_path" not in info["capabilities"]:
                issues.append("当前已加载控制器不支持连续圆弧路径")
            for f in frames:
                field.save_image(folder / f"top-{f.sequence}.png", f.image)
            wf = field.sample(wrist)[0]
            field.save_image(folder / "wrist.png", wf.image)
            field.save_image(folder / "overview.jpg", field.sample(usb, 4)[-1].image)
            field.stationary(reader)
            origin = reader.idle()
            if (
                identity(origin) != identity(state)
                or not model.near(origin["positions"], state["positions"])
                or origin["command_generation"] != state["command_generation"]
                or field.binding(read()) != field.binding(devices)
            ):
                raise RuntimeError("采集时控制器、起点或相机发生变化")
            if reviewed is None:
                steps = route(view, origin["positions"], tool, position_only=True)
            else:
                # Execution reobserves the board, but only the operator-reviewed
                # geometry is sent for controller preflight. Newly visible IDs
                # must not silently add visits or change the return primitive.
                board.check_reviewed(reviewed["board"], view)
                steps = reviewed["steps"]
            path_limits = info.get(
                "native_curve_limits" if args.path_mode == "rounded" else "linear_path_limits"
            )
            ratios = None
            if not issues:
                try:
                    ratios = preview_visit_path(
                        client,
                        origin,
                        steps,
                        path_limits,
                        reviewed.get("planned_ratios") if reviewed is not None else None,
                    ).get("planned_ratios")
                except (ValueError, RuntimeError) as exc:
                    issues.append(f"路径预检未通过：{exc}")
                else:
                    for phase, maximum in limits.items():
                        if args.speeds[phase] > maximum:
                            issues.append(f"{PHASES[phase][0]}请求超过控制器声明的 {maximum}% 上限")
                    for phase, maximum in acceleration_limits.items():
                        if args.accelerations[phase] > maximum:
                            issues.append(
                                f"{PHASES[phase][0]}加速度超过控制器声明的 {maximum}% 上限"
                            )
            if pending:
                issues.append("上次验证已中断，请先核对停点与释放状态，再重新预览")
            job.check()
            if source_files != [
                hashlib.sha256(p.read_bytes()).hexdigest() for p in self.source.watch_paths()
            ]:
                raise RuntimeError("配置或标定文件在预检期间改变，请重新预览")
            plan = dict(
                schema_version=7,
                source_files=source_files,
                position_only=True,
                mode="hardware",
                station_id=station,
                robot_id=args.robot,
                camera_id=args.camera,
                wrist_id=args.wrist,
                tool_id=args.tool,
                tool=entry,
                calibration=bundle["manifest"],
                activation=bundle.get("activation"),
                overview_device=usb.config.device,
                ros_domain=int(os.environ["ROS_DOMAIN_ID"]),
                devices=field.binding(devices),
                controller=ns,
                server=client.server_instance,
                controller_identity=identity(state),
                generation=origin["command_generation"],
                start=origin["positions"],
                start_tcp_m=tip_position(origin["positions"], tool),
                board=view,
                steps=steps,
                contact_profile=None,
                rounds=1,
                require_50_30=False,
                target_rates=None,
                line_speed=None,
                line_acceleration=None,
                linear_path_limits=path_limits,
                planned_ratios=ratios,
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
                # The board is the fresh observation; steps refer to the sealed
                # review, not a new route reconstructed from that observation.
                plan["reviewed_plan_sha256"] = digest(reviewed)
            field.plan_files(folder, plan, frames)
            yield (
                Preview(plan, folder, limits, acceleration_limits),
                board,
                client,
                top,
                wrist,
                usb,
                read,
                marker,
                args,
            )

    def directory(self):
        folder = self.root / "runs" / ("verify_" + uuid.uuid4().hex)
        folder.mkdir(parents=True)
        return folder

    def preview(self, data, job):
        with self.session(data, self.directory(), job) as (draft, *_):
            return draft

    def execute(self, data, preview, job):
        folder = self.directory()
        job.progress(run=folder.name, phase="preflight")
        sealed = json.loads((preview.folder / "plan.json").read_text())
        with self.session(data, folder, job, reviewed=sealed) as (
            current,
            board,
            client,
            top,
            wrist,
            usb,
            read,
            marker,
            args,
        ):
            review(sealed, job.sha, current.plan, board)
            if sealed.get("source_files") != current.plan["source_files"]:
                raise ValueError("配置或标定文件在预览后改变，请重新预览")
            if (
                sealed["board"]["visit_speeds"] != data["speeds"]
                or sealed["board"].get("visit_accelerations") != data["accelerations"]
                or preview.limits != current.limits
                or preview.acceleration_limits != current.acceleration_limits
            ):
                raise ValueError("控制器能力、速度或加速度已改变")
            for name, checksum in sealed["image_sha256"].items():
                if (
                    Path(name).name != name
                    or hashlib.sha256((preview.folder / name).read_bytes()).hexdigest() != checksum
                ):
                    raise ValueError("预览图像已改变")
            paths = self.source.watch_paths()
            frozen = [p.read_bytes() for p in paths]
            latest, entry, issues = self.source.calibration(args)
            if (
                issues
                or latest["manifest"] != sealed["calibration"]
                or latest["activation"] != sealed["activation"]
                or entry != sealed["tool"]
                or self.source.bindings().get(args.robot) != sealed["controller"]
            ):
                raise RuntimeError("标定、工具或控制器绑定已改变")

            def bound():
                job.check()
                return field.binding(read()) == sealed["devices"] and all(
                    p.read_bytes() == v for p, v in zip(paths, frozen, strict=True)
                )

            if not bound():
                raise RuntimeError("现场设备绑定已改变")
            state = PreflightFeedback(client, job).idle()
            if (
                identity(state) != sealed["controller_identity"]
                or state["command_generation"] != sealed["generation"]
                or not model.near(state["positions"], sealed["start"], model.REST_RANGE)
            ):
                raise RuntimeError("执行前控制器或起点已改变，请重新预览")
            preview_visit_path(
                client,
                state,
                sealed["steps"],
                sealed["linear_path_limits"],
                sealed["planned_ratios"],
            )
            run = VerificationRun(sealed, client, top, wrist, usb, None, board, folder, bound)
            job.check()
            with (preview.folder / "plan.used").open("x") as file:
                file.write(folder.name)
            atomic_json(folder / "reviewed-plan.json", sealed)
            atomic_json(
                marker,
                dict(
                    plan_sha256=job.sha,
                    controller=sealed["controller"],
                    robot_id=args.robot,
                    run=str(folder.resolve()),
                    time=time.time(),
                ),
            )
            try:
                job.attach(run)
                result = run.run()
                if not result.get("stop_confirmed") or result["status"] != "completed":
                    raise RuntimeError("未确认停止和释放")
                marker.unlink()
                return result
            finally:
                job.progress(
                    stop_confirmed=run.report.get("stop_confirmed", False),
                    pending=marker.exists(),
                    run=folder.name,
                )
