"""Native ROS services and post-commit parameter persistence against real Redis."""

import json
import os
import signal
import subprocess
import sys
import time
import uuid

import pytest

if os.getenv("ROBOT_TEST_ROS") != "1":
    pytest.skip("Set ROBOT_TEST_ROS=1 in an isolated DDS domain", allow_module_level=True)

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rcl_interfaces.srv import GetParameters
from rclpy.parameter import Parameter
from robot_runtime_common.parameters import ParameterSpec
from robot_status_interfaces.srv import DeleteStatus, GetStatus, ListStatus, SetStatus
from robot_status_redis import RedisBackend
from robot_status_redis.parameters import configure
from std_msgs.msg import String


def test_ros_crud_and_accepted_parameters_persist(redis_server, tmp_path):
    assert os.getenv("ROS_LOCALHOST_ONLY") == "1"
    assert int(os.getenv("ROS_DOMAIN_ID", "0")) not in (0, 42)
    port, _, _ = redis_server
    prefix = "dds_" + uuid.uuid4().hex[:8]
    namespace = "/" + prefix
    snapshot = tmp_path / "saved.json"
    config = tmp_path / "status.json"
    config.write_text(
        json.dumps(
            {
                "shared": {
                    "parameters": {
                        "redis_port": port,
                        "redis_key_prefix": prefix,
                        "web_port": 0,
                        "auto_save_file_path": str(snapshot),
                        "save_interval_s": 0.1,
                    }
                }
            }
        )
    )
    rclpy.init()
    probe = rclpy.create_node(
        "settings_probe",
        namespace=namespace,
        parameter_overrides=[
            Parameter("parameter_store", value="redis"),
            Parameter("redis_port", value=port),
            Parameter("redis_key_prefix", value=prefix),
        ],
    )
    received = []
    probe.create_subscription(String, namespace + "/robot_status/events", received.append, 10)
    backend = RedisBackend(port=port, key_prefix=prefix)
    log = (tmp_path / "status.log").open("w+")
    process = subprocess.Popen(
        [
            "ros2",
            "launch",
            "robot_status_redis",
            "robot_status.launch.py",
            "config_file:=" + str(config),
            "namespace:=" + namespace,
            "python:=" + sys.executable,
        ],
        stdout=log,
        stderr=subprocess.STDOUT,
    )

    def wait(predicate, seconds=5):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if predicate():
                return
            if process.poll() is not None:
                log.seek(0)
                raise AssertionError(log.read())
            rclpy.spin_once(probe, timeout_sec=0.02)
        raise AssertionError("Condition timed out")

    def call(name, kind, request):
        client = probe.create_client(kind, namespace + "/robot_status/" + name)
        assert client.wait_for_service(timeout_sec=5)
        future = client.call_async(request)
        wait(future.done)
        response = future.result()
        probe.destroy_client(client)
        return response

    parameters = None
    try:
        assert call(
            "set", SetStatus, SetStatus.Request(ns="settings/test", key="rate", value="10.0")
        ).success
        result = call("get", GetStatus, GetStatus.Request(ns="settings/test", key="rate"))
        assert result.success and json.loads(result.value) == 10.0
        # CRUD services must not replace Node's built-in parameter services.
        client = probe.create_client(GetParameters, namespace + "/robot_status_node/get_parameters")
        assert client.wait_for_service(timeout_sec=5)
        future = client.call_async(GetParameters.Request(names=["config_file", "redis_port"]))
        wait(future.done)
        assert future.result().values[0].string_value == str(config)
        assert future.result().values[1].integer_value == port
        probe.destroy_client(client)
        listed = call("list", ListStatus, ListStatus.Request(ns="settings/test"))
        assert json.loads(listed.status_dict)["settings/test"]["rate"]["persistent"]
        assert not call("get", GetStatus, GetStatus.Request(ns="missing", key="key")).success
        assert call(
            "delete", DeleteStatus, DeleteStatus.Request(ns="settings/test", key="rate")
        ).success
        assert backend.get_status("settings/test", "rate") is None
        wait(lambda: bool(received))
        parameters = configure(
            probe,
            {
                "rate": ParameterSpec(5.0, mutable=True, persist=True, minimum=1, maximum=30),
                "identity": ParameterSpec("camera_a"),
            },
        )
        # A later validator rejects this otherwise in-range value. It must not be saved.
        probe.add_on_set_parameters_callback(
            lambda items: SetParametersResult(
                successful=all(p.name != "rate" or p.value != 13.0 for p in items),
                reason="test veto",
            )
        )
        assert probe.set_parameters_atomically([Parameter("rate", value=12.0)]).successful
        wait(
            lambda: backend.get_status("parameters" + namespace + "/settings_probe", "values")
            == {"rate": 12.0}
        )
        assert not probe.set_parameters_atomically([Parameter("rate", value=13.0)]).successful
        assert not probe.set_parameters_atomically(
            [Parameter("identity", value="different")]
        ).successful
        parameters.save()
        assert backend.get_status("parameters" + namespace + "/settings_probe", "values") == {
            "rate": 12.0
        }
        wait(lambda: snapshot.is_file() and len(json.loads(snapshot.read_text())["entries"]) == 1)
        assert probe.get_parameter("rate").value == 12.0
        parameters.close()
        probe.destroy_node()
        probe = rclpy.create_node(
            "settings_probe",
            namespace=namespace,
            parameter_overrides=[
                Parameter("parameter_store", value="redis"),
                Parameter("redis_port", value=port),
                Parameter("redis_key_prefix", value=prefix),
                Parameter("config_defaults", value='{"rate": 6.0}'),
            ],
        )
        parameters = configure(
            probe,
            {
                "rate": ParameterSpec(5.0, mutable=True, persist=True, minimum=1, maximum=30),
            },
        )
        assert parameters["rate"] == 12.0  # accepted saved value beats inventory defaults
    finally:
        if parameters:
            parameters.close()
            parameters.store.backend.close()
        process.send_signal(signal.SIGINT)
        process.wait(timeout=10)
        backend.close()
        probe.destroy_node()
        rclpy.shutdown()
        log.close()
