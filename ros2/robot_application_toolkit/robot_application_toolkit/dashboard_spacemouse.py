"""Read-only Joy observation for dashboards; never owns or commands a robot."""

import math
import threading
import time
import uuid

from .teleop import ZERO, TeleopConfig, TeleopGate


class SpaceMouseInput:
    def __init__(self, node, topic="/spacenav/joy"):
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import Joy

        self.node, self.topic = node, topic
        self.config = TeleopConfig()
        self.gate = TeleopGate(self.config)
        self.lock = threading.Lock()
        self.instance = uuid.uuid4().hex
        self.generation = 0
        self.sequence = 0
        self.received = None
        self.stamp = None
        self.source = None
        self.twist = ZERO
        self.neutral = False
        self.reason = "waiting_for_input"
        self.subscription = node.create_subscription(
            Joy,
            topic,
            self.receive,
            QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
            ),
        )

    def _invalidate(self, reason):
        if self.reason != reason:
            self.generation += 1
        self.reason = reason
        self.received = None
        self.twist = ZERO
        self.neutral = False
        self.gate.inhibit(reason)

    def receive(self, message):
        now = time.monotonic()
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        age = self.node.get_clock().now().nanoseconds * 1e-9 - stamp
        # Humble callbacks do not expose MessageInfo. Require one graph endpoint
        # and a fresh, advancing source timestamp instead of guessing its origin.
        publishers = self.node.get_publishers_info_by_topic(self.topic)
        axes = list(message.axes)
        with self.lock:
            if len(publishers) != 1:
                self._invalidate("publisher_unavailable")
                return
            source = tuple(publishers[0].endpoint_gid)
            if self.source != source:
                self._invalidate("source_changed")
                self.source, self.stamp = source, None
            if self.received is not None and now - self.received >= self.config.input_timeout:
                self._invalidate("input_timeout")
            if (
                len(axes) != 6
                or any(not math.isfinite(v) for v in axes)
                or stamp <= 0
                or not 0 <= age < self.config.input_timeout
                or (self.stamp is not None and stamp <= self.stamp)
            ):
                self._invalidate("invalid_input")
                return
            self.stamp, self.received = stamp, now - age
            self.sequence += 1
            self.gate.receive(axes, list(message.buttons), now)
            self.twist = self.gate.sample(now) or ZERO
            self.neutral = all(abs(v) <= self.config.deadzone for v in axes)
            self.reason = self.gate.reason

    def snapshot(self):
        publishers = self.node.get_publishers_info_by_topic(self.topic)
        with self.lock:
            if len(publishers) != 1 or tuple(publishers[0].endpoint_gid) != self.source:
                self._invalidate("publisher_unavailable")
            now = time.monotonic()
            age = None if self.received is None else now - self.received
            if age is not None and not 0 <= age < self.config.input_timeout:
                self._invalidate("input_timeout")
            return {
                "topic": self.topic,
                "available": self.received is not None,
                "reason": self.reason,
                "age_s": age,
                "timeout_s": self.config.input_timeout,
                "source": f"{self.instance}:{self.generation}",
                "sequence": self.sequence,
                "neutral": self.neutral,
                "linear": list(self.twist[:3]),
                "angular": list(self.twist[3:]),
                "frame": "base",
            }
