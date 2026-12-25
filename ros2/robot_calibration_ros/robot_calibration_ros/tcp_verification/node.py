"""Portable TCP feature verification node. No robot or camera startup."""

import argparse
import json
import tempfile
import time
from pathlib import Path

from robot_runtime_common.processes import ComponentLock

from .geometry import cartesian_route
from .recipe import DEFAULTS, Preview
from .session import Console


class Rehearsal:
    """Synthetic local geometry only; no ROS clients, control or measurement."""

    mode = "sim"

    def __init__(self, defaults=None, viewer_assets=None, *, toolkit=None):
        self.defaults = defaults or DEFAULTS
        self.toolkit = Path(toolkit) if toolkit else None
        self.viewer_assets = {"viewer": {"vendor": Path(viewer_assets)}} if viewer_assets else {}
        self.temp = tempfile.TemporaryDirectory(prefix="board-rehearsal-")

    def active(self):
        return None

    def preview(self, data, job):
        home = [0.27, 0.19, 0.11]
        orientation = [0.0, 0.0, 0.0, 1.0]
        x, y, z = home
        xyz = [
            [x - 0.048 + col * 0.012, y + 0.01 + row * 0.012, z - 0.025]
            for row in range(4)
            for col in range(5)
        ]
        pattern = data.get("pattern")
        pattern_metadata = {}
        if pattern is not None:
            import numpy as np
            from robot_calibration import CameraCalibration
            from robot_calibration.pattern_contract import planar_points

            if self.toolkit is None:
                raise ValueError("未配置 camera_calibration_toolkit 路径")
            workflow = CameraCalibration.validated_pattern(self.toolkit, pattern)
            pattern = workflow.pattern_config
            pattern_metadata = dict(
                pattern_sha256=workflow.pattern_sha256, pattern_source=workflow.pattern_source()
            )
            points = planar_points(workflow.pattern).copy()
            points += np.array([x, y + 0.05, z - 0.025]) - points.mean(axis=0)
            xyz = points.tolist()
        view = dict(
            **pattern_metadata,
            pattern=pattern,
            tilt_deg=0,
            reference=dict(xyz=xyz),
            visit_speeds=data["speeds"],
            visit_accelerations=data["accelerations"],
            point_distance_mm=data["point_distance_mm"],
            path_mode=data["path_mode"],
            targets=[dict(index=i, point_m=p) for i, p in enumerate(xyz)],
        )
        from .rounded import rounded_route

        steps = (rounded_route if data["path_mode"] == "rounded" else cartesian_route)(
            view, home, orientation
        )
        plan = dict(
            mode="sim",
            start_tcp_m=home,
            orientation=orientation,
            created_unix=time.time(),
            config=data,
            board=view,
            steps=steps,
            blockers=[],
            calibration=dict(version="sim"),
        )
        return Preview(plan, Path(self.temp.name), {})

    def execute(self, data, preview, job):
        if preview.plan["board"].get("pattern_source"):
            from robot_calibration import CameraCalibration

            workflow = CameraCalibration.validated_pattern(self.toolkit, data["pattern"])
            if (
                workflow.pattern_source() != preview.plan["board"]["pattern_source"]
                or workflow.pattern_sha256 != preview.plan["board"]["pattern_sha256"]
            ):
                raise ValueError("标定板定义或实现已改变，请重新预览")
        for step in preview.plan["steps"]:
            job.check()
            phase = step["phase"]
            job.progress(phase=phase, index=step["index"], requested=step["speed"])
            job.cancelled.wait(0.06)
            if phase == "lift":
                job.progress(count=job.details.get("count", 0) + 1)
        job.check()
        return dict(status="rehearsed", contact_verified=False)


def serve(backend, station, port, *, node_name="tcp_verification"):
    import signal

    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String
    from std_srvs.srv import Trigger

    from robot_calibration_ros.calibration.web import CalibrationWeb

    lock = ComponentLock(f"scara-verification:{station}:{backend.mode}")
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node(node_name, namespace="/" + station)
    app = Console(backend, station)
    web = None
    quitting = False

    def shutdown(*_):
        nonlocal quitting
        quitting = True

    def cancel(_, response):
        response.message = app.stop()["status"]
        response.success = True
        return response

    previous = {s: signal.signal(s, shutdown) for s in (signal.SIGINT, signal.SIGTERM)}
    try:
        if backend.mode == "hardware":
            app.viewer = backend.viewer(node)
        publisher = node.create_publisher(String, "~/state", 1)
        node.create_timer(
            0.25, lambda: publisher.publish(String(data=json.dumps(app.state(), allow_nan=False)))
        )
        node.create_service(Trigger, "~/cancel", cancel)
        web = CalibrationWeb(app, "127.0.0.1", port, root_path="/verify", api_prefix="/api/verify/")
        print(
            f"TCP feature verification ({backend.mode}): http://127.0.0.1:{web.server.server_port}/",
            flush=True,
        )
        while not quitting and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        app.close()
        if web:
            web.close()
        if app.viewer:
            app.viewer.close()
        node.destroy_node()
        rclpy.try_shutdown()
        lock.close()
        for sig, handler in previous.items():
            signal.signal(sig, handler)


def main():
    from .backend import load_backend
    from .source import FileSource

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("sim", "hardware"), default="sim")
    parser.add_argument("--config", type=lambda value: Path(value) if value else None)
    parser.add_argument("--station-id", default="robot_lab")
    parser.add_argument("--dashboard-port", type=int, default=8101)
    parser.add_argument(
        "--camera-toolkit-root",
        type=lambda value: Path(value) if value else None,
        help="Pattern picker toolkit checkout",
    )
    parser.add_argument(
        "--viewer-assets",
        type=lambda value: Path(value) if value else None,
        help="Local Three.js/URDF viewer vendor directory for rehearsal",
    )
    args = parser.parse_args()
    if args.mode == "hardware":
        if not args.config:
            parser.error("--config is required in hardware mode")
        source = FileSource.load(args.config)
        backend = load_backend(source.config.get("adapter", "moveit_sequence"), source)
        station = source.station
    else:
        toolkit = args.camera_toolkit_root
        if toolkit is None and args.config:
            toolkit = FileSource.load(args.config).toolkit
        backend = Rehearsal(viewer_assets=args.viewer_assets, toolkit=toolkit)
        station = args.station_id
    serve(backend, station, args.dashboard_port)


if __name__ == "__main__":
    main()
