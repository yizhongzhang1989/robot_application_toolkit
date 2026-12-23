"""Reusable browser gateway proxy to a robot's public ROS control contract."""

import base64
import signal
from contextlib import contextmanager
from contextvars import ContextVar
from pathlib import Path
from tempfile import TemporaryDirectory

import uvicorn

from .configuration_parameters import CONFIGURATION_OPERATIONS
from .control_transport import OPERATIONS, READS
from .ros_state import RosRobotClient

POSITIONAL = {
    "acquire_control": ("owner", "ttl_s"),
    "renew_control": ("ttl_s",),
    "freedrive": ("enabled",),
    "firmware_mode": ("mode",),
    "save_settings": ("name",),
    "load_settings": ("name",),
    "motion": ("motion_id",),
    "apply_calibration": ("job_id",),
    "calibration_file": ("job_id", "name"),
}


class RosDashboard:
    configuration_via_parameters = True

    def __init__(self, namespace):
        self.client = RosRobotClient(
            namespace=namespace, node_name="dashboard", node_namespace=namespace, timeout=5.0
        )
        self.session = ContextVar("robot_dashboard_request", default=None)
        self.downloads = TemporaryDirectory(prefix="robot-dashboard-")

    @contextmanager
    def scope(self, token):
        scoped = self.client.scoped(token)
        reset = self.session.set(scoped)
        try:
            yield
        finally:
            self.session.reset(reset)
            scoped.close()

    def state(self):
        return self.client.state()  # Fresh subscribed topic, never a polling RPC.

    def _call(self, operation, payload):
        client = self.session.get()
        if client is None:
            with self.scope(None):
                return self._call(operation, payload)
        if operation not in READS and client.server_instance is None:
            client._rpc("info")  # Pin this transaction before sending a command.
        if operation in CONFIGURATION_OPERATIONS:
            return getattr(client, operation)(**payload)
        return client._rpc(operation, payload)

    def calibration_file(self, job_id, name):
        import uuid

        data = self._call("calibration_file", dict(job_id=job_id, name=name))
        path = Path(self.downloads.name) / uuid.uuid4().hex
        path.write_bytes(base64.b64decode(data["base64"], validate=True))
        return path

    def __getattr__(self, operation):
        if operation not in OPERATIONS | CONFIGURATION_OPERATIONS:
            raise AttributeError(operation)

        def invoke(*args, **kwargs):
            names = POSITIONAL.get(operation, ())
            if len(args) > len(names) or set(names[: len(args)]) & kwargs.keys():
                raise TypeError("invalid ROS operation arguments")
            return self._call(operation, dict(zip(names, args), **kwargs))

        return invoke

    def close(self):
        self.client.close()
        self.downloads.cleanup()


class DashboardServer(uvicorn.Server):
    def handle_exit(self, sig, frame):
        # Terminal Ctrl+C and launch forwarding represent the same shutdown.
        # A duplicate SIGINT must not skip the lifespan that closes ROS clients.
        if self.should_exit and sig == signal.SIGINT:
            return
        super().handle_exit(sig, frame)
