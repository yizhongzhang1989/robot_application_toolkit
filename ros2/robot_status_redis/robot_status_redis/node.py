"""Directly launchable ROS CRUD services over the shared local Redis store."""

import json
import time

import rclpy
import redis
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from robot_runtime_common.parameters import NodeConfig, ParameterSpec
from robot_status_interfaces.srv import DeleteStatus, GetStatus, ListStatus, SetStatus
from std_msgs.msg import String

from . import codec
from .parameters import backend_from, connection_specs
from .persistence import SnapshotFile
from .redis_backend import StoreError
from .web import StatusWeb, json_view


class RobotStatusNode(Node):
    def __init__(self):
        super().__init__("robot_status_node")
        self.backend = self.web = self.snapshot = self.subscription = self.lease = None
        self.config = NodeConfig(
            self,
            {
                **connection_specs(),
                "auto_save_file_path": ParameterSpec(""),
                "save_interval_s": ParameterSpec(1.0, minimum=0.1, maximum=60.0),
                "persistent_namespaces": ParameterSpec(["parameters", "settings"]),
                "status_ttl_s": ParameterSpec(5.0, minimum=0.1),
                "web_host": ParameterSpec("127.0.0.1"),
                "web_port": ParameterSpec(8005, minimum=0, maximum=65535),
                "mode": ParameterSpec("local", choices=("local", "sim", "hardware")),
            },
        )
        try:
            self.backend = backend_from(self.config)
            self.backend.ping()
            self.lease = self.backend.redis.lock(
                self.backend.prefix + "service_owner",
                timeout=10,
                blocking=False,
                thread_local=False,
            )
            if not self.lease.acquire():
                raise RuntimeError("Another status service owns this Redis prefix")
            path = self.config["auto_save_file_path"]
            if path:
                self.snapshot = SnapshotFile(self.backend, path)
                self.snapshot.restore()
            self.publisher = self.create_publisher(String, "robot_status/events", 10)
            self.health = self.create_publisher(String, "robot_status/health", 1)
            self.status_services = [
                self.create_service(SetStatus, "robot_status/set", self._set),
                self.create_service(GetStatus, "robot_status/get", self._get),
                self.create_service(ListStatus, "robot_status/list", self._list),
                self.create_service(DeleteStatus, "robot_status/delete", self._delete),
            ]
            self.subscription = self.backend.redis.pubsub(ignore_subscribe_messages=True)
            self.subscription.subscribe(self.backend.channel)
            self.create_timer(0.05, self._events)
            self.create_timer(min(1.0, self.config["save_interval_s"]), self._heartbeat)
            self.create_timer(self.config["save_interval_s"], self._save)
            if self.config["web_port"]:
                self.web = StatusWeb(self.backend, self.config["web_host"], self.config["web_port"])
            self._error = None
        except Exception:
            self.close()
            self.destroy_node()
            raise

    def _invoke(self, response, action):
        try:
            action()
            response.success = True
            response.message = "OK"
        except (StoreError, ValueError, TypeError, KeyError) as exc:
            response.success = False
            response.message = type(exc).__name__
        return response

    def _set(self, request, response):
        def action():
            persistent = any(
                request.ns == ns or request.ns.startswith(ns + "/")
                for ns in self.config["persistent_namespaces"]
            )
            self.backend.set_status(
                request.ns,
                request.key,
                codec.loads(request.value),
                persistent=persistent,
                ttl_s=None if persistent else self.config["status_ttl_s"],
            )

        return self._invoke(response, action)

    def _get(self, request, response):
        def action():
            entry = self.backend.get_entry(request.ns, request.key)
            if entry is None:
                raise KeyError("Status key does not exist")
            response.value = json.dumps(json_view(entry["value"]), allow_nan=False)

        return self._invoke(response, action)

    def _list(self, request, response):
        def action():
            status = self.backend.list_status(request.ns or None)
            response.namespaces = sorted(status)
            response.status_dict = json.dumps(json_view(status), allow_nan=False)

        return self._invoke(response, action)

    def _delete(self, request, response):
        return self._invoke(response, lambda: self.backend.delete_status(request.ns, request.key))

    def _events(self):
        try:
            for _ in range(100):
                event = self.subscription.get_message(timeout=0)
                if event is None:
                    break
                if event["type"] == "message":
                    self.publisher.publish(String(data=event["data"]))
        except redis.RedisError:
            self._error = "Redis notification connection unavailable; rescan after reconnect"

    def _heartbeat(self):
        try:
            self.lease.extend(10, replace_ttl=True)
            self.health.publish(
                String(
                    data=json.dumps(
                        {
                            "ready": self._error is None,
                            "error": self._error,
                            "id": "status_store",
                            "mode": self.config["mode"],
                            "received_unix": time.time(),
                        }
                    )
                )
            )
        except redis.RedisError:
            self.get_logger().error("Status service lost its Redis ownership; stopping")
            rclpy.try_shutdown(context=self.context)

    def _save(self):
        try:
            if self.snapshot:
                # Never save under an expired service lease.
                if not self.lease.owned():
                    raise StoreError("Status service no longer owns prefix")
                self.snapshot.save()
            self._error = None
        except (StoreError, redis.RedisError, OSError, ValueError):
            self._error = "Persistent configuration could not be saved"

    def close(self):
        if self.web:
            self.web.close()
        if self.subscription:
            self.subscription.close()
        if self.lease:
            try:
                if self.lease.owned():
                    if self.snapshot:
                        self.snapshot.save()
                    self.lease.release()
            except (redis.RedisError, StoreError, OSError, ValueError):
                pass
        if self.backend:
            self.backend.close()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = RobotStatusNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node:
            node.close()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
