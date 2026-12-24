"""Use a newer, identity-bound ROS observation before the cached sample expires."""

import time
from collections import deque

from dobot_control.hardware import FREEZE_LIMIT

from robot_calibration_ros.calibration.scara import M1FeedbackReader
from robot_calibration_ros.point_capture import identity, require_idle

from .scara_probe import monitor_feedback


class _WaitingForMeasurement(RuntimeError):
    """An unchanged native packet cannot count towards a stationary window."""


class PreflightFeedback:
    """Observe an idle shared controller, regardless of which client enabled it."""

    def __init__(self, client, job):
        self.client, self.job = client, job
        self.reader = M1FeedbackReader(self)
        self.binding = None
        self.pending = None

    def _check(self, sample):
        self.job.check()
        clock = sample["feedback_clock"]
        graph = sample["ros2_control"]
        binding = (
            identity(sample),
            sample["command_generation"],
            clock["freeze_faults"],
            (sample["enabled"], graph["armed"], graph["claimed"]),
        )
        if self.binding is None:
            self.binding = binding
        if binding != self.binding:
            raise RuntimeError("预检时控制器、控制状态、反馈代次或冻结故障计数改变")
        if self.pending is None and not sample["feedback_frozen"]:
            return sample
        monitor_feedback(sample, time.time(), self.binding[2])
        stamp = sample["timestamp_ms"]
        if type(stamp) is not int or stamp <= 0:
            raise RuntimeError("预检缺少有效的设备时钟")
        now = time.monotonic()
        if self.pending is None:
            self.pending = stamp, now + FREEZE_LIMIT - sample["feedback_age"]
        previous, deadline = self.pending
        if now >= deadline or stamp < previous:
            raise RuntimeError("预检未在规定时限内收到推进的测量")
        if not sample["feedback_frozen"]:
            if stamp <= previous:
                raise RuntimeError("重复帧结束后设备时钟未推进")
            require_idle(sample, released=None)
            self.pending = None
            return sample
        if (
            sample["mode"] != "idle"
            or sample["device_mode"] != "idle"
            or not sample["enabled"]
            or sample.get("read_only") is not False
            or graph["stopping"]
            or (graph["armed"] and not sample["command_ready"])
            or any(
                sample.get(k)
                for k in (
                    "motion",
                    "running",
                    "drag",
                    "jog",
                    "paused",
                    "streaming",
                    "controller_alarm",
                    "recovery_required",
                    "stop_unconfirmed",
                    "outside_workcell",
                    "outside_command_limits",
                    "rearm_outside_anchor",
                )
            )
        ):
            raise RuntimeError("等待新测量期间机器人状态或控制权异常")
        raise _WaitingForMeasurement()

    def state(self):
        # M1FeedbackReader clears its stationarity window on a rejected sample.
        return self._check(self.client.state())

    def _wait(self, read):
        while True:
            self.job.check()
            try:
                return read()
            except _WaitingForMeasurement:
                remaining = self.pending[1] - time.monotonic()
                if remaining <= 0:
                    raise RuntimeError("等待 M1 新测量超时") from None
                self.job.cancelled.wait(min(0.025, remaining))

    def read(self):
        return self._wait(self.reader.read)

    def idle(self):
        sample = self._wait(lambda: self._check(self.client.query_state()))
        require_idle(sample, released=None)
        return sample


def snapshot(s, now):
    return dict(
        source_time=s.get("timestamp"),
        transport_ms=round(1000 * (now - s["timestamp"]), 2),
        device_ms=s.get("timestamp_ms"),
        driver=s.get("driver_monotonic"),
        measurement_s=s.get("feedback_age"),
        packet_s=s.get("feedback_packet_age"),
        frozen=s.get("feedback_frozen"),
        clock=s.get("feedback_clock"),
        mode=s.get("mode"),
        errors=s.get("errors"),
        feedback_generation=s.get("feedback_generation"),
    )


def armed(s):
    return (
        s.get("enabled")
        and not s.get("drag")
        and not s.get("jog")
        and not s.get("stop_unconfirmed")
        and not s.get("recovery_required")
        and s["ros2_control"]["armed"]
        and not s["ros2_control"]["stopping"]
    )


class FeedbackMonitor:
    def __init__(self):
        self.recent = deque(maxlen=12)
        self.fresh = None
        self.refreshes = 0

    def read(self, client, expected, freeze_faults, position_only):
        topic = client.state()
        now = time.time()
        started = time.monotonic()
        self.recent.append(snapshot(topic, now))
        if (
            not position_only
            or topic.get("feedback_frozen")
            or topic["feedback_age"] < 0.10
            or topic.get("feedback_backend") != "cpp"
            or topic.get("backend") != "hardware"
            or not topic.get("connected")
            or topic.get("errors")
            or topic.get("mode") == "fault"
            or topic["feedback_clock"]["freeze_faults"] != freeze_faults
            or identity(topic) != expected
            or not armed(topic)
        ):
            self.fresh = None
            return topic

        # Never use another read to cover a stale topic or a fault. A previous
        # service sample may supersede this exact cached message only while it
        # is still fresh itself. Never synthesize a fresh time or duplicate bit.
        if (
            self.fresh
            and self.fresh[0]
            == (topic["timestamp"], topic["timestamp_ms"], topic["driver_monotonic"])
            and 0 <= now - topic["timestamp"] < 0.2
        ):
            _, observed, received = self.fresh
            result = dict(
                observed, feedback_age=observed["feedback_age"] + time.monotonic() - received
            )
            monitor_feedback(result, now, freeze_faults)
            return result
        self.fresh = None
        monitor_feedback(topic, now, freeze_faults)
        budget = min(0.020, 0.195 - max(topic["feedback_age"], now - topic["timestamp"]))
        if budget < 0.005:
            return topic
        with client.scoped() as observer:
            observer.server_instance = client.server_instance
            observer.timeout = budget
            try:
                current = observer.query_state()
            except TimeoutError:
                # No retry. The original observation still faces the normal watchdog.
                return dict(topic, feedback_age=topic["feedback_age"] + time.monotonic() - started)
        received = time.monotonic()
        now = time.time()
        self.recent.append(snapshot(current, now))
        if identity(current) != expected or current["timestamp_ms"] < topic["timestamp_ms"]:
            raise RuntimeError("控制器、反馈代次或设备时钟变化")
        if not 0 <= now - topic["timestamp"] < 0.2:
            raise RuntimeError("ROS 状态流超时")
        monitor_feedback(current, now, freeze_faults)
        if not armed(current):
            raise RuntimeError("实时控制互锁已改变")
        current = dict(current, feedback_age=current["feedback_age"] + now - current["timestamp"])
        if (
            current["timestamp"] <= topic["timestamp"]
            or current["driver_monotonic"] <= topic["driver_monotonic"]
        ):
            return dict(topic, feedback_age=topic["feedback_age"] + received - started)
        if current["timestamp_ms"] == topic["timestamp_ms"] and not current["feedback_frozen"]:
            return dict(topic, feedback_age=topic["feedback_age"] + received - started)
        self.fresh = (
            (topic["timestamp"], topic["timestamp_ms"], topic["driver_monotonic"]),
            current,
            received,
        )
        self.refreshes += 1
        return current
