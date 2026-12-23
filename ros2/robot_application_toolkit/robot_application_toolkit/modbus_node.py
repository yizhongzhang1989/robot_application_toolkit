"""ROS service owner and per-slave client for a shared RTU bus."""

import termios
import threading
import time

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException
from robot_application_interfaces.srv import ModbusRequest

from .modbus import ModbusMaster, SerialLine


class ModbusDevice:
    """Bounded calls from a mutually exclusive device group on a multi-threaded executor."""

    def __init__(self, node, service, mode, slave_id, timeout_s):
        self.client = node.create_client(
            ModbusRequest, service, callback_group=MutuallyExclusiveCallbackGroup()
        )
        self.mode, self.slave_id, self.timeout = mode, slave_id, timeout_s

    def request(self, function, address, count=1, values=()):
        if not self.client.service_is_ready():
            raise OSError("RTU service unavailable")
        request = ModbusRequest.Request(
            mode=self.mode,
            slave_id=self.slave_id,
            function_code=function,
            address=address,
            count=count,
            values=list(values),
            deadline_unix=time.time() + self.timeout,
        )
        future = self.client.call_async(request)
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(self.timeout):
            self.client.remove_pending_request(future)
            raise TimeoutError("RTU service timeout; result unknown")
        result = future.result()
        if not result.success:
            raise OSError(result.error)
        return list(result.values)


def serve(node):
    def param(name, default):
        return node.declare_parameter(name, default, ParameterDescriptor(read_only=True)).value

    mode = param("mode", "sim")
    if mode not in ("sim", "hardware"):
        raise ValueError("mode must be sim or hardware")
    grants = []
    for target in param("writable", "").split():
        slave, function, address = map(int, target.split(":"))
        if not 1 <= slave <= 247 or function not in (5, 6) or not 0 <= address <= 65535:
            raise ValueError("expected slave:function:address write grants")
        grants.append((slave, function, address))
    line = None
    if mode == "hardware":
        line = SerialLine(
            param("port", ""),
            param("baudrate", 9600),
            param("parity", "none"),
            param("stopbits", 1),
            param("timeout_s", 0.25),
        )
    master = ModbusMaster(line, grants)

    def handle(req, response):
        try:
            if req.mode != mode:
                raise ValueError("RTU mode mismatch")
            response.values = master.transact(
                req.slave_id,
                req.function_code,
                req.address,
                req.count,
                req.values,
                req.deadline_unix,
            )
            response.success = True
        except (ValueError, OSError, termios.error) as exc:
            response.error = str(exc)
        return response

    try:
        node.create_service(ModbusRequest, "~/request", handle)
        node.get_logger().info(f"RTU {mode}, write grants: {grants}")
        rclpy.spin(node)
    finally:
        if line is not None:
            line.close()


def main():
    rclpy.init()
    node = rclpy.create_node("modbus_rtu")
    try:
        serve(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
