"""Standalone ROS calibration node. Discovery and startup never command a robot."""

import importlib.util
import json
import math
import re
import signal
import time
import uuid
from pathlib import Path

import rclpy
from industry_cv_interfaces.srv import CalibrationCommand
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .console import CalibrationConsole
from .web import CalibrationWeb


def installed_assets(descriptor):
    """Use installed controller resources, without a station manifest or source checkout."""
    presentation = descriptor.get("presentation", {})
    package = presentation.get("package", "")
    if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", package):
        return None
    spec = importlib.util.find_spec(package)
    if spec is None or not spec.submodule_search_locations:
        return None
    # Colcon symlink installs link individual files rather than whole directories.
    # Locate resources beside the real package initializer, so safe_child can retain
    # its strict containment checks for every browser-requested asset.
    root = (
        Path(spec.origin).resolve().parent
        if spec.origin
        else Path(next(iter(spec.submodule_search_locations))).resolve()
    )
    dashboard = presentation.get("dashboard_url", "")
    return dict(
        model=root / "assets/model",
        model_file=presentation.get("model_file"),
        vendor=root / "web/vendor",
        dashboard=dashboard if re.fullmatch(r"http://127\.0\.0\.1:[0-9]{1,5}", dashboard) else None,
    )


class CalibrationNode(Node):
    node_name = "camera_calibration"
    console_type = CalibrationConsole
    command_type = CalibrationCommand
    api_prefix = "/api/calibration/"
    root_path = "/calibration"
    requires_toolkit = True
    extra_defaults = {}

    def console_parameters(self, values, pattern):
        return dict(toolkit_root=values["toolkit_root"], pattern=pattern)

    def __init__(self, *, freeze_startup=False, **kwargs):
        super().__init__(self.node_name, **kwargs)
        self.console = self.web = None
        self.instance = self.node_name + "_" + uuid.uuid4().hex
        defaults = {
            "station_id": "workstation",
            "mode": "sim",
            "toolkit_root": "",
            "data_dir": str(Path.home() / ".local/share/industry_cv/calibration"),
            "pattern_file": "",
            "dashboard_host": "127.0.0.1",
            "dashboard_port": 8097,
            **self.extra_defaults,
        }
        values = {key: self.declare_parameter(key, value).value for key, value in defaults.items()}
        try:
            if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", values["station_id"]):
                raise ValueError("station_id must be a ROS name")
            if values["mode"] not in {"sim", "hardware"}:
                raise ValueError("mode must be sim or hardware")
            if self.requires_toolkit and not values["toolkit_root"]:
                raise ValueError("toolkit_root must explicitly locate camera_calibration_toolkit")
            pattern = (
                json.loads(Path(values["pattern_file"]).read_text())
                if values["pattern_file"]
                else None
            )
            self.console = self.console_type(
                node=self,
                station_id=values["station_id"],
                mode=values["mode"],
                data_dir=values["data_dir"],
                asset_resolver=installed_assets,
                **self.console_parameters(values, pattern),
            )
            self.console._prepare()
            if freeze_startup:
                from robot_application_toolkit.process_gc import freeze_startup_heap

                policy = freeze_startup_heap()
                self.get_logger().info("Startup GC policy: " + json.dumps(policy))
            self.console._start()
            self.status_publisher = self.create_publisher(String, "~/status", 1)
            self.create_timer(0.5, self.publish_status)
            self.create_service(
                self.command_type,
                "~/command",
                self.command,
                callback_group=ReentrantCallbackGroup(),
            )
            self.create_service(
                Trigger, "~/cancel", self.cancel, callback_group=ReentrantCallbackGroup()
            )
            if values["dashboard_port"]:
                self.web = CalibrationWeb(
                    self.console,
                    values["dashboard_host"],
                    values["dashboard_port"],
                    root_path=self.root_path,
                    api_prefix=self.api_prefix,
                )
                self.get_logger().info(
                    f"{self.node_name} dashboard: http://{values['dashboard_host']}:{values['dashboard_port']}"
                )
        except Exception:
            self.close()
            self.destroy_node()
            raise

    def publish_status(self):
        state = self.console.state(details=False)
        message = {
            "schema_version": 1,
            "server_instance": self.instance,
            "mode": state["mode"],
            "robots": state["robots"],
            "cameras": state["cameras"],
            "session_id": state["selected"]["id"] if state["selected"] else None,
            "job": state["job"],
            "board": state["board"],
            "motion_authorized": False,
        }
        self.status_publisher.publish(String(data=json.dumps(message, allow_nan=False)))

    def command(self, request, response):
        response.server_instance, response.request_id = self.instance, request.request_id
        try:
            if request.schema_version != 1:
                raise ValueError("unsupported schema_version")
            if request.operation == "state":
                result = self.console.state()
            else:
                if request.server_instance != self.instance:
                    raise ValueError("server instance changed; read state and reconcile")
                if (
                    not math.isfinite(request.deadline_unix)
                    or not 0 < request.deadline_unix - time.time() <= 30
                ):
                    raise ValueError("request deadline must be within the next 30 seconds")
                if len(request.payload_json) > 1_000_000:
                    raise ValueError("request too large")
                payload = json.loads(request.payload_json or "{}")
                if not isinstance(payload, dict):
                    raise ValueError("payload must be an object")
                payload["request_id"] = request.request_id
                result = self.console.post(self.api_prefix + request.operation, payload)
            response.success, response.result_json = True, json.dumps(result, allow_nan=False)
        except Exception as exc:
            response.success, response.message = False, str(exc)
        return response

    def cancel(self, request, response):
        self.console.cancel.set()
        try:
            for robot_id, control in list(self.console.controls.items()):
                if control.snapshot()["active"]:
                    self.console.post(self.api_prefix + "stop", {"robot_id": robot_id})
            response.success, response.message = (
                True,
                "Cancellation requested; observe job terminal state",
            )
        except Exception as exc:
            response.success, response.message = False, str(exc)
        return response

    def close(self):
        if self.web:
            self.web.close()
            self.web = None
        if self.console:
            self.console.close()
            self.console = None


def main(args=None):
    run_node(CalibrationNode, args)


def run_node(node_type, args=None):
    rclpy.init(args=args)
    node = None
    executor = MultiThreadedExecutor(num_threads=4)
    try:
        # This process owns the policy. Importing/embedding the console never
        # changes another application's GC configuration. Commands open afterwards.
        node = node_type(freeze_startup=True)
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # A terminal signal and launch's forwarded copy can arrive during cleanup.
        # Complete cancellation and lease cleanup exactly once.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        if node:
            node.close()
        executor.shutdown(timeout_sec=5)
        if node:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
