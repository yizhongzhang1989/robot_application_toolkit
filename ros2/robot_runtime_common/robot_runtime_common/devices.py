"""Versioned device declarations and expiring identities; never motion authorization."""

import copy
import math
import re
import time

NAME = re.compile(r"[A-Za-z_][A-Za-z0-9_]*\Z")
TOPIC = re.compile(r"(?:/[A-Za-z_][A-Za-z0-9_]*)+\Z")
TYPE = re.compile(r"[a-z][a-z0-9_]*/msg/[A-Za-z][A-Za-z0-9_]*\Z")


def finite_positive(value, maximum=60):
    return type(value) in (float, int) and math.isfinite(value) and 0 < value <= maximum


def validate_descriptor(value):
    if not isinstance(value, dict) or type(value.get("schema_version")) is not int:
        raise ValueError("device declaration requires schema_version")
    if value["schema_version"] != 1:
        raise ValueError("unsupported device schema")
    for key in ("station_id", "id", "instance_id"):
        if not isinstance(value.get(key), str) or not NAME.fullmatch(value[key]):
            raise ValueError(f"invalid device {key}")
        if len(value[key]) > 128:
            raise ValueError(f"device {key} too long")
    if value.get("kind") not in {"camera", "sensor", "robot"}:
        raise ValueError("unsupported device kind")
    if value.get("mode") not in {"sim", "hardware"}:
        raise ValueError("device mode must be explicit")
    if type(value.get("sequence")) is not int or value["sequence"] < 1:
        raise ValueError("invalid declaration sequence")
    if not finite_positive(value.get("ttl_s"), 30):
        raise ValueError("device ttl_s must be within (0, 30]")
    stamp = value.get("issued_unix")
    if type(stamp) not in (int, float) or not math.isfinite(stamp) or stamp <= 0:
        raise ValueError("invalid declaration timestamp")
    endpoints = value.get("topics")
    if not isinstance(endpoints, dict) or not 1 <= len(endpoints) <= 32:
        raise ValueError("declare 1..32 data topics")
    for role, endpoint in endpoints.items():
        if not isinstance(role, str) or not NAME.fullmatch(role) or not isinstance(endpoint, dict):
            raise ValueError("invalid endpoint role")
        if not isinstance(endpoint.get("name"), str) or not TOPIC.fullmatch(endpoint["name"]):
            raise ValueError("endpoint name must be an absolute ROS topic")
        if not isinstance(endpoint.get("type"), str) or not TYPE.fullmatch(endpoint["type"]):
            raise ValueError("endpoint type must be package/msg/Type")
        if endpoint.get("qos") not in {"sensor_data", "reliable"}:
            raise ValueError("unsupported endpoint QoS")
        if not finite_positive(endpoint.get("max_age_s")):
            raise ValueError("invalid endpoint max_age_s")
    services = value.get("services", {})
    if not isinstance(services, dict) or set(services) - {"stop", "control"}:
        raise ValueError("unsupported discovered services")
    if "stop" in services:
        stop = services["stop"]
        if (
            value["kind"] != "robot"
            or not isinstance(stop, dict)
            or stop.get("type") != "std_srvs/srv/Trigger"
            or not isinstance(stop.get("name"), str)
            or not TOPIC.fullmatch(stop["name"])
        ):
            raise ValueError("invalid robot stop service")
    if "control" in services:
        control = services["control"]
        if (
            value["kind"] != "robot"
            or not isinstance(control, dict)
            or control.get("type") != "robot_application_interfaces/srv/Control"
            or not isinstance(control.get("name"), str)
            or not TOPIC.fullmatch(control["name"])
        ):
            raise ValueError("invalid robot control service")
    if value["kind"] == "robot" and endpoints.get("state", {}).get("type") != "std_msgs/msg/String":
        raise ValueError("robot requires the v1 JSON state topic")
    if (
        value["kind"] == "camera"
        and endpoints.get("image", {}).get("type") != "sensor_msgs/msg/Image"
    ):
        raise ValueError("camera requires sensor_msgs/Image")
    return copy.deepcopy(value)


def identity(descriptor):
    return {k: v for k, v in descriptor.items() if k not in {"issued_unix", "sequence"}}


class DeviceDirectory:
    """Independent publisher instances conflict; retained old heartbeats expire by source time."""

    def __init__(self, station_id, mode, *, clock=time.monotonic, wall_clock=time.time):
        self.station_id, self.mode = station_id, mode
        self.clock, self.wall_clock = clock, wall_clock
        self.instances = {}

    def receive(self, value):
        descriptor = validate_descriptor(value)
        if descriptor["station_id"] != self.station_id or descriptor["mode"] != self.mode:
            return False
        age = self.wall_clock() - descriptor["issued_unix"]
        if age < -0.5 or age >= descriptor["ttl_s"]:
            return False
        key = (descriptor["id"], descriptor["instance_id"])
        previous = self.instances.get(key)
        if previous is not None:
            old, _ = previous
            if descriptor["sequence"] <= old["sequence"]:
                return False
            if descriptor["issued_unix"] <= old["issued_unix"]:
                return False
            if identity(descriptor) != identity(old):
                raise ValueError("device endpoints are immutable within an instance")
        if previous is None and len(self.instances) >= 512:
            for old_key, (old, received) in list(self.instances.items()):
                if (
                    max(self.clock() - received, self.wall_clock() - old["issued_unix"])
                    >= old["ttl_s"]
                ):
                    del self.instances[old_key]
            if len(self.instances) >= 512:
                raise ValueError("device directory instance limit reached")
        self.instances[key] = (descriptor, self.clock())
        return True

    def snapshot(self):
        groups = {}
        for (device_id, _), (descriptor, received) in self.instances.items():
            age = max(self.clock() - received, self.wall_clock() - descriptor["issued_unix"])
            groups.setdefault(device_id, []).append((descriptor, age))
        result = {}
        for device_id, instances in groups.items():
            live = [d for d, age in instances if 0 <= age < d["ttl_s"]]
            status = "online" if len(live) == 1 else "conflict" if live else "offline"
            result[device_id] = {
                "status": status,
                "descriptor": copy.deepcopy(live[0]) if len(live) == 1 else None,
            }
        return result


def topic_endpoint(name, type_name, *, max_age_s=2.0, qos="sensor_data"):
    return {"name": name, "type": type_name, "qos": qos, "max_age_s": max_age_s}
