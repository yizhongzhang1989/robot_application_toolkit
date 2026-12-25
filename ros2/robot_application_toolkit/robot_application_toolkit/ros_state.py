"""ROS state and leased command transactions; no HTTP fallback or device startup."""

import copy
import json
import math
import re
import threading
import time
import uuid
from urllib.parse import unquote

from .client import RobotClient
from .control_transport import finite_json


class RosControlUnavailable(RuntimeError):
    """Discovery failed before the client sent this service request."""


class RosRobotClient(RobotClient):
    """Use ``namespace`` for robot endpoints; ``node_namespace`` places the client node.

    Named application roles can set both node arguments. Independent clients
    retain unique names by default, including executors created by ``fork()``.
    """

    def __init__(
        self,
        url=None,
        namespace=None,
        timeout=2.0,
        *,
        control_token=None,
        server_instance=None,
        state_topic=None,
        control_service=None,
        read_only=False,
        declared_info=None,
        config_file=None,
        config_key="",
        node_name=None,
        node_namespace=None,
    ):
        # The former (url, namespace) call shape remains accepted, but URL is never used.
        if namespace is None:
            namespace, url = url, None
        if not isinstance(namespace, str) or not re.fullmatch(
            r"(?:/[A-Za-z_][A-Za-z0-9_]*)+", namespace
        ):
            raise ValueError("namespace must be an absolute non-root ROS namespace")
        if not math.isfinite(timeout) or not 0 < timeout <= 30:
            raise ValueError("timeout must be within (0, 30] seconds")
        self.namespace, self.url, self.timeout = namespace, url, timeout
        self.read_only = read_only
        self.declared_info = copy.deepcopy(declared_info or {})
        self.state_topic = state_topic or namespace + "/state"
        self.control_service = control_service or namespace + "/control"
        for endpoint in (self.state_topic, self.control_service):
            if not isinstance(endpoint, str) or not re.fullmatch(
                r"(?:/[A-Za-z_][A-Za-z0-9_]*)+", endpoint
            ):
                raise ValueError("ROS endpoints must be absolute names")
        self.control_token, self.server_instance = control_token, server_instance
        self.last_request_id = None
        self._closed = False
        self._service = None
        self._service_lock = threading.RLock()
        import uuid

        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.signals import SignalHandlerOptions
        from robot_runtime_common.parameters import ParameterSpec
        from robot_status_redis.parameters import configure
        from std_msgs.msg import String

        self._rclpy = rclpy
        self._condition = threading.Condition()
        self._state = None
        self._received = 0
        self._context = Context()
        rclpy.init(context=self._context, signal_handler_options=SignalHandlerOptions.NO)
        self._node = Node(
            node_name or "station_robot_feedback_" + uuid.uuid4().hex[:12],
            namespace=node_namespace,
            context=self._context,
            use_global_arguments=False,
        )
        self._parameters = configure(
            self._node,
            {
                "robot_namespace": ParameterSpec(namespace, choices=(namespace,)),
                "state_topic": ParameterSpec(self.state_topic, choices=(self.state_topic,)),
                "control_service": ParameterSpec(
                    self.control_service, choices=(self.control_service,)
                ),
                "read_only": ParameterSpec(bool(read_only), choices=(bool(read_only),)),
                "timeout_s": ParameterSpec(float(timeout), minimum=0.01, maximum=30.0),
            },
            config_file=config_file,
            config_key=config_key,
        )
        self.timeout = self._parameters["timeout_s"]
        self._node.create_subscription(String, self.state_topic, self._receive, 1)
        self._executor = SingleThreadedExecutor(context=self._context)
        self._executor.add_node(self._node)
        self._thread = threading.Thread(target=self._spin, daemon=True)
        self._thread.start()

    def _spin(self):
        from rclpy.executors import ExternalShutdownException

        try:
            self._executor.spin()
        except ExternalShutdownException:
            pass
        except Exception:
            if self._context is not None and self._context.ok():
                raise

    @classmethod
    def from_device(cls, descriptor, *, mode, timeout=2.0):
        """Bind declared endpoints; creating a client never acquires control or enables motors."""
        if (
            descriptor.get("kind") != "robot"
            or descriptor.get("mode") != mode
            or mode not in {"hardware", "sim"}
        ):
            raise ValueError("robot declaration mode mismatch")
        state = descriptor["topics"]["state"]
        control = descriptor.get("services", {}).get("control")
        if state["type"] != "std_msgs/msg/String" or (
            control is not None and control["type"] != "robot_application_interfaces/srv/Control"
        ):
            raise ValueError("unsupported robot ROS contract")
        return cls(
            namespace="/robot",
            timeout=timeout,
            state_topic=state["name"],
            control_service=control["name"] if control else None,
            read_only=control is None,
            declared_info=descriptor.get("information"),
        )

    def fork(self, *, timeout=None):
        """Independent ROS executor for cleanup, preserving this exact lease and server identity."""
        return type(self)(
            namespace=self.namespace,
            node_namespace=self._node.get_namespace(),
            timeout=self.timeout if timeout is None else timeout,
            control_token=self.control_token,
            server_instance=self.server_instance,
            state_topic=self.state_topic,
            control_service=self.control_service,
            read_only=self.read_only,
            declared_info=self.declared_info,
        )

    def scoped(self, control_token=None):
        """Request-local identity over this client's shared transport.

        The owner must outlive scopes. Closing a scope never closes the shared
        executor; lease and server identity changes remain local to the request.
        """
        from robot_application_interfaces.srv import Control

        with self._service_lock:
            if self._closed or getattr(self, "_shared_owner", self)._closed:
                raise RuntimeError("ROS client is closed")
            if self._service is None and not self.read_only:
                self._service = self._node.create_client(Control, self.control_service)
            scoped = copy.copy(self)
        scoped.control_token, scoped.server_instance = control_token, None
        scoped._shared_owner = self
        return scoped

    def _rpc(self, operation, payload=None, *, timeout=None):
        if self.read_only:
            if operation == "info":
                return copy.deepcopy(self.declared_info)
            raise RuntimeError("read-only ROS device has no declared control service")
        from robot_application_interfaces.srv import Control

        budget = self.timeout if timeout is None else timeout
        if not math.isfinite(budget) or not 0 < budget <= 30:
            raise ValueError("timeout must be within (0, 30] seconds")
        payload_json = json.dumps(payload or {}, allow_nan=False)
        deadline = time.monotonic() + budget
        with self._service_lock:
            if self._closed or getattr(self, "_shared_owner", self)._closed:
                raise RuntimeError("ROS client is closed")
            if self._service is None and not self.read_only:
                self._service = self._node.create_client(Control, self.control_service)
            service = self._service
        if not service.wait_for_service(timeout_sec=max(0.0, deadline - time.monotonic())):
            raise RosControlUnavailable("ROS control service unavailable; request not sent")
        request = Control.Request()
        request.schema_version = 1
        request.request_id = uuid.uuid4().hex
        request.operation, request.payload_json = operation, payload_json
        request.server_instance = self.server_instance or ""
        request.control_token = self.control_token or ""
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError("ROS control discovery timed out; request not sent")
        request.deadline_unix = time.time() + remaining
        self.last_request_id = request.request_id
        done = threading.Event()
        future = service.call_async(request)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(max(0.0, deadline - time.monotonic())):
            service.remove_pending_request(future)
            raise TimeoutError(
                "ROS result unknown for request " + request.request_id + "; not retried"
            )
        response = future.result()
        if response.request_id != request.request_id:
            raise RuntimeError("ROS response request identity mismatch")
        if self.server_instance is not None and response.server_instance != self.server_instance:
            raise RuntimeError("ROS controller restarted; create a new explicit control session")
        if not response.success:
            raise RuntimeError("ROS " + response.code + ": " + response.message)
        self.server_instance = response.server_instance
        return finite_json(json.loads(response.result_json))

    def _request(self, method, path, payload=None, timeout=None):
        if method == "POST" and path in {"frames", "settings", "settings/restore"}:
            operation = {
                "frames": self.configure_frames,
                "settings": self.configure_settings,
                "settings/restore": self.restore_settings,
            }[path]
            return operation(**(payload or {}))
        reads = {"info": "info", "state": "state", "frames": "frames", "settings": "settings"}
        writes = {
            "enable": "enable",
            "disable": "disable",
            "stop": "stop",
            "gripper": "gripper",
            "freedrive": "freedrive",
            "control/acquire": "acquire_control",
            "control/renew": "renew_control",
            "control/release": "release_control",
            "movej": "movej",
            "movel": "movel",
            "movec": "movec",
            "trajectory": "trajectory",
            "stream/joints": "servo_joints",
            "stream/tcp": "servo_pose",
            "stream/twist": "servo_twist",
            "experimental/firmware-mode": "firmware_mode",
            "experimental/firmware-joints": "firmware_joints",
            "experimental/holding-damping": "holding_damping",
            "experimental/hold-reference": "hold_reference",
            "experimental/holding-damping/restore": "holding_damping",
            "experimental/holding-stiffness": "holding_stiffness",
            "experimental/holding-stiffness-reduction": "holding_stiffness_reduction",
            "experimental/holding-gains/accept": "holding_gains_accept",
            "experimental/holding-damping/adopt-bounded": "holding_derating_adopt",
            "experimental/holding-damping/derate": "derate_holding_damping",
            "experimental/holding-stiffness/paired": "paired_holding_stiffness",
            "experimental/holding-damping/paired": "paired_holding_damping",
            "experimental/holding-effort-reduction": "holding_effort_reduction",
        }
        if method == "GET" and path.startswith("motions/"):
            operation, payload = "motion", {"motion_id": unquote(path[len("motions/") :])}
        else:
            operation = (reads if method == "GET" else writes if method == "POST" else {}).get(path)
        if operation is None:
            raise ValueError("operation has no ROS contract")
        if method == "POST" and path == "experimental/holding-damping/restore":
            payload = dict(payload or {}, restore=True)
        # Handshake pins the server instance. It never acquires a lease or enables hardware.
        budget = self.timeout if timeout is None else timeout
        deadline = time.monotonic() + budget
        if self.server_instance is None and method != "GET":
            self._rpc("info", timeout=budget)
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError("ROS handshake timed out; command not sent")
        return self._rpc(operation, payload, timeout=remaining)

    def motion(self, motion_id, *, cursor=None):
        """Read motion status, or a bounded page of optional sequence evidence."""
        if cursor is None:
            return super().motion(motion_id)
        return self._rpc("motion", dict(motion_id=motion_id, cursor=cursor))

    def query_state(self):
        """Read a fresh controller snapshot through ROS service during explicit recovery."""
        return self._request("GET", "state")

    def request_status(self, request_id):
        return self._rpc("request_status", {"request_id": request_id})

    def preview_cartesian_path(self, poses, *, speed=0.005, angular_speed=0.05):
        return self._rpc(
            "preview_cartesian_path",
            dict(poses=poses, speed=speed, angular_speed=angular_speed),
            timeout=30,
        )

    def configure_frames(self, *, tool=None, reference=None, tcp=None, revision=None):
        from .configuration_parameters import frame_parameters

        self.set_parameters(
            frame_parameters(tcp=tcp, tool=tool, reference=reference),
            frames_revision=revision,
        )
        return self.frames()

    def configure_settings(self, changes, revision=None):
        from .configuration_parameters import encode_setting

        fields = self.settings()["fields"]
        self.set_parameters(
            {k: encode_setting(v, fields.get(k)) for k, v in changes.items()},
            settings_revision=revision,
        )
        return dict(accepted=True, changed=list(changes), **self.settings())

    def restore_settings(self, name, revision=None, content_hash=None):
        from .configuration_parameters import encode_setting, frame_parameters

        saved = self._rpc("load_settings", {"name": name})
        if content_hash is not None and saved["content_hash"] != content_hash:
            raise RuntimeError("Saved profile changed; read it again before restoring")
        frames = saved["frames"]
        if "tcp" in frames and "tool" in frames:
            from .tcp_configuration import TcpConfiguration, definition

            config = TcpConfiguration(frames["tcp"]["mount_frame"], frames["tcp"])
            active = config.definitions[config.active]
            tool = definition(frames["tool"])
            if any(
                not math.isclose(a, b, abs_tol=1e-12)
                for a, b in zip(active["position"], tool["position"])
            ) or not math.isclose(
                abs(sum(a * b for a, b in zip(active["orientation"], tool["orientation"]))),
                1.0,
                abs_tol=1e-12,
            ):
                raise ValueError("Saved TCP configuration and tool pose disagree")
        fields = self.settings()["fields"]
        values = {k: encode_setting(v, fields.get(k)) for k, v in saved["values"].items()}
        values.update(
            frame_parameters(
                tcp=frames.get("tcp"),
                tool=frames.get("tool") if "tcp" not in frames else None,
                reference=frames.get("reference"),
            )
        )
        self.set_parameters(
            values, settings_revision=revision, frames_revision=self.frames()["revision"]
        )
        return dict(accepted=True, changed=list(saved["values"]), **self.settings())

    def set_parameters(self, changes, *, frames_revision=None, settings_revision=None):
        """Set typed configuration through the standard atomic parameter service.

        No automatic retry or persistence. A timeout requires readback; standard
        parameter services do not provide the control service's request cache.
        """
        from rcl_interfaces.srv import SetParametersAtomically
        from rclpy.parameter import Parameter

        if self.read_only:
            raise RuntimeError("Read-only robot client")
        info = self.info()
        endpoint = info.get("parameters_node")
        if not endpoint:
            raise RuntimeError("Controller has no standard configuration parameter interface")
        values = dict(changes)
        if any(name.startswith("transaction.") for name in values):
            raise ValueError("Transaction context is supplied by the client")
        values.update(
            {
                "transaction.server_instance": self.server_instance,
                "transaction.control_token": self.control_token or "",
                "transaction.deadline_unix": time.time() + self.timeout,
            }
        )
        for key, revision in (("frames", frames_revision), ("settings", settings_revision)):
            if revision is not None:
                if type(revision) is not int or revision < 0:
                    raise ValueError("Configuration revision must be a nonnegative integer")
                values[f"transaction.{key}_revision"] = revision
        request = SetParametersAtomically.Request(
            parameters=[
                Parameter(name, value=value).to_parameter_msg() for name, value in values.items()
            ]
        )
        deadline = time.monotonic() + self.timeout
        service = self._node.create_client(
            SetParametersAtomically, endpoint + "/set_parameters_atomically"
        )
        try:
            if not service.wait_for_service(timeout_sec=self.timeout):
                raise RuntimeError("ROS parameter service unavailable; request not sent")
            if time.monotonic() >= deadline:
                raise TimeoutError("Parameter discovery timed out; request not sent")
            done = threading.Event()
            future = service.call_async(request)
            future.add_done_callback(lambda _: done.set())
            if not done.wait(max(0.0, deadline - time.monotonic())):
                service.remove_pending_request(future)
                raise TimeoutError(
                    "ROS parameter result unknown; read back configuration, not retried"
                )
            result = future.result().result
            if not result.successful:
                raise RuntimeError("ROS parameters rejected: " + result.reason)
            return result
        finally:
            self._node.destroy_client(service)

    def _receive(self, message):
        try:
            state = finite_json(json.loads(message.data))
            if not isinstance(state, dict):
                state = None
        except (ValueError, TypeError):
            state = None
        with self._condition:
            self._state, self._received = state, time.monotonic()
            self._condition.notify_all()

    def state(self):
        if hasattr(self, "_shared_owner"):
            if self._closed:
                raise RuntimeError("ROS client is closed")
            return self._shared_owner.state()
        if self._closed:
            raise RuntimeError("ROS client is closed")
        with self._condition:
            if self._state is None:
                self._condition.wait(timeout=min(self.timeout, 0.5))
            elapsed = time.monotonic() - self._received
            if self._state is None or elapsed > 0.2:
                raise RuntimeError("ROS robot state is missing, invalid or stale")
            state = copy.deepcopy(self._state)
        age = state.get("feedback_age")
        state["feedback_age"] = elapsed + age if age is not None else None
        return state

    def close(self):
        if hasattr(self, "_shared_owner"):
            self._closed = True
            return
        if self._closed:
            return
        self._closed = True
        self._executor.shutdown(timeout_sec=2)
        self._thread.join(timeout=2)
        self._parameters.close()
        self._node.destroy_node()
        self._context.try_shutdown()
