"""ROS device discovery and type-driven subscriptions for existing and future devices."""

import copy
import json
import math
import threading
import time
import uuid

from .devices import DeviceDirectory, identity, validate_descriptor
from .feedback import validate_state


def discovery_qos():
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    return QoSProfile(
        depth=64,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )


class DeviceAnnouncer:
    """Call from the owning node, or explicitly attach an adapter to existing topics."""

    def __init__(self, node, descriptor, *, ttl_s=2.0):
        from std_msgs.msg import String

        self.node = node
        self.lock = threading.RLock()
        self.closed = False
        self.message_type = String
        self.descriptor = validate_descriptor(
            dict(
                copy.deepcopy(descriptor),
                schema_version=1,
                instance_id="instance_" + uuid.uuid4().hex,
                ttl_s=ttl_s,
                sequence=1,
                issued_unix=time.time(),
            )
        )
        self.publisher = node.create_publisher(
            String, "/" + descriptor["station_id"] + "/devices", discovery_qos()
        )
        self.timer = node.create_timer(min(0.5, ttl_s / 3), self.publish)
        self.publish()

    def publish(self):
        with self.lock:
            if self.closed:
                return
            self.descriptor["sequence"] += 1
            self.descriptor["issued_unix"] = time.time()
            self.publisher.publish(
                self.message_type(data=json.dumps(self.descriptor, allow_nan=False))
            )

    def close(self):
        with self.lock:
            if self.closed:
                return
            self.closed = True
            self.node.destroy_timer(self.timer)
            self.node.destroy_publisher(self.publisher)


class DeviceSubscriber:
    """Hot-plug data consumption. Discovery and data freshness are separate evidence."""

    def __init__(self, node, station_id, mode, *, on_message=None, subscribe_data=True):
        if type(subscribe_data) is not bool or (not subscribe_data and on_message is not None):
            raise ValueError(
                "subscribe_data must be boolean; catalog-only readers have no callback"
            )
        from std_msgs.msg import String

        self.node = node
        self.directory = DeviceDirectory(station_id, mode)
        self.on_message = on_message
        self.subscribe_data = subscribe_data
        self.lock = threading.RLock()
        self.closed = False
        self.bindings, self.samples, self.errors = {}, {}, {}
        self.type_errors = {}
        self.invalid_declarations = 0
        self.subscription = node.create_subscription(
            String, "/" + station_id + "/devices", self._declaration, discovery_qos()
        )
        self.timer = node.create_timer(0.2, self._reconcile)

    def _declaration(self, message):
        with self.lock:
            if self.closed:
                return
            try:
                self.directory.receive(json.loads(message.data))
            except (ValueError, TypeError, KeyError):
                self.invalid_declarations += 1

    def _reconcile(self):
        from rclpy.qos import qos_profile_sensor_data
        from rosidl_runtime_py.utilities import get_message

        with self.lock:
            if self.closed or not self.subscribe_data:
                return
            snapshot = self.directory.snapshot()
            desired = {
                key: value["descriptor"]
                for key, value in snapshot.items()
                if value["status"] == "online"
            }
            for key, (descriptor, subscriptions) in list(self.bindings.items()):
                if key not in desired or identity(descriptor) != identity(desired[key]):
                    for subscription in subscriptions:
                        self.node.destroy_subscription(subscription)
                    del self.bindings[key]
                    self.samples.pop(key, None)
                    self.errors.pop(key, None)
                    self.type_errors.pop(key, None)
            for key, descriptor in desired.items():
                if key in self.bindings:
                    continue
                subscriptions = []
                self.errors[key] = {}
                for role, endpoint in descriptor["topics"].items():
                    try:
                        subscriptions.append(
                            self.node.create_subscription(
                                get_message(endpoint["type"]),
                                endpoint["name"],
                                lambda message, d=descriptor, r=role: self._receive(d, r, message),
                                qos_profile_sensor_data if endpoint["qos"] == "sensor_data" else 1,
                            )
                        )
                    except (ImportError, AttributeError, ValueError, RuntimeError) as exc:
                        self.errors[key][role] = type(exc).__name__
                self.bindings[key] = (descriptor, subscriptions)
            for key, descriptor in desired.items():
                self.type_errors[key] = {
                    role: "topic_type_mismatch"
                    for role, endpoint in descriptor["topics"].items()
                    if any(
                        p.topic_type != endpoint["type"]
                        for p in self.node.get_publishers_info_by_topic(endpoint["name"])
                    )
                }

    def _receive(self, descriptor, role, message):
        key = descriptor["id"]
        with self.lock:
            if self.closed:
                return
            current = self.directory.snapshot().get(key, {})
            if (
                current.get("status") != "online"
                or current["descriptor"]["instance_id"] != descriptor["instance_id"]
            ):
                return
            now, source_age, error = time.time(), 0.0, None
            timestamp = None
            if hasattr(message, "header"):
                timestamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
                source_age = now - timestamp
            endpoint_type = descriptor["topics"][role]["type"]
            if endpoint_type == "sensor_msgs/msg/Image" and (
                message.width <= 0
                or message.height <= 0
                or message.step < message.width
                or not message.encoding
                or len(message.data) != message.height * message.step
            ):
                error = "invalid_image_layout"
            if endpoint_type == "sensor_msgs/msg/CompressedImage" and not message.data:
                error = "empty_compressed_image"
            if descriptor["kind"] == "robot" and role == "state":
                try:
                    state = json.loads(message.data)
                    error = validate_state(state)
                    if not error:
                        source_age = state["feedback_age"]
                        if "timestamp" in state:
                            timestamp = state["timestamp"]
                            if type(timestamp) not in (int, float) or not math.isfinite(timestamp):
                                error = "invalid_source_timestamp"
                                timestamp = None
                            else:
                                source_age = max(source_age, now - timestamp)
                        if not state["connected"] or state["errors"]:
                            error = "controller_disconnected_or_fault"
                        backend_mode = (
                            "sim" if state.get("backend") == "simulation" else state.get("backend")
                        )
                        if "backend" in state and backend_mode != descriptor["mode"]:
                            error = "controller_mode_mismatch"
                except (ValueError, TypeError):
                    error = "invalid_robot_state"
            previous = self.samples.get(key, {}).get(role)
            if (
                timestamp is not None
                and previous
                and previous[3] is not None
                and timestamp <= previous[3]
            ):
                error = "non_increasing_timestamp"
            if not math.isfinite(source_age) or source_age < -0.5:
                error = "invalid_source_timestamp"
            highest_stamp = (
                max(timestamp, previous[3])
                if timestamp is not None and previous and previous[3] is not None
                else timestamp
            )
            self.samples.setdefault(key, {})[role] = (
                time.monotonic(),
                max(0.0, source_age),
                error,
                highest_stamp,
            )
            if (
                self.on_message
                and error is None
                and role not in self.type_errors.get(key, {})
                and source_age < descriptor["topics"][role]["max_age_s"]
            ):
                self.on_message(descriptor, role, message)

    def report(self):
        with self.lock:
            result = self.directory.snapshot()
            for key, item in result.items():
                item["topics"] = {}
                descriptor = item["descriptor"]
                if descriptor is None:
                    continue
                for role, endpoint in descriptor["topics"].items():
                    sample = self.samples.get(key, {}).get(role)
                    reason, age = (
                        ("waiting_for_data" if self.subscribe_data else "not_subscribed"),
                        None,
                    )
                    if role in self.errors.get(key, {}):
                        reason = "unsupported_type:" + self.errors[key][role]
                    elif role in self.type_errors.get(key, {}):
                        reason = self.type_errors[key][role]
                    elif sample:
                        received, source_age, error, _ = sample
                        age = time.monotonic() - received + source_age
                        reason = error or ("fresh" if age < endpoint["max_age_s"] else "stale_data")
                    item["topics"][role] = {
                        "fresh": reason == "fresh",
                        "reason": reason,
                        "age_s": age,
                    }
            return result

    def close(self):
        with self.lock:
            if self.closed:
                return
            self.closed = True
            self.node.destroy_timer(self.timer)
            self.node.destroy_subscription(self.subscription)
            for _, subscriptions in self.bindings.values():
                for subscription in subscriptions:
                    self.node.destroy_subscription(subscription)
            self.bindings.clear()
