"""Generic ROS feedback with the common HTTP command API; no model-specific imports."""

import copy
import json
import threading
import time

from .client import RobotClient


class RosRobotClient(RobotClient):
    def __init__(self, url, namespace, timeout=2.0):
        super().__init__(url, timeout=timeout)
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.signals import SignalHandlerOptions
        from std_msgs.msg import String

        self._rclpy = rclpy
        self._condition = threading.Condition()
        self._state = None
        self._received = 0
        self._context = Context()
        rclpy.init(context=self._context, signal_handler_options=SignalHandlerOptions.NO)
        self._node = Node("station_robot_feedback", context=self._context)
        self._node.create_subscription(String, namespace.rstrip("/") + "/state", self._receive, 1)
        self._executor = SingleThreadedExecutor(context=self._context)
        self._executor.add_node(self._node)
        self._thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._thread.start()

    def _receive(self, message):
        try:
            state = json.loads(message.data)
            if not isinstance(state, dict):
                state = None
        except (ValueError, TypeError):
            state = None
        with self._condition:
            self._state, self._received = state, time.monotonic()
            self._condition.notify_all()

    def state(self):
        with self._condition:
            if self._state is None:
                self._condition.wait(timeout=min(self.timeout, 0.5))
            elapsed = time.monotonic() - self._received
            if self._state is None or elapsed > 0.2:
                raise RuntimeError("ROS robot state is missing, invalid or stale")
            state = copy.deepcopy(self._state)
        state["feedback_age"] = elapsed + state.get("feedback_age", 1.0)
        return state

    def close(self):
        self._executor.shutdown(timeout_sec=2)
        self._thread.join(timeout=2)
        self._node.destroy_node()
        self._rclpy.shutdown(context=self._context)
