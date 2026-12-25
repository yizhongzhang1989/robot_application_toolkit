"""Read-only failure details for MoveIt versions whose error code has no text.

Preview details match both serialized request and response, never a global last
error. Actual planning duration distinguishes otherwise identical failed replies.
Action details bind to the original goal UUID. Neither authorizes execution.
"""

import hashlib
import json
import threading
import time
from collections import deque


def fingerprint(message):
    from rclpy.serialization import serialize_message

    return hashlib.sha256(serialize_message(message)).hexdigest()


def exception_text(error):
    return str(error).strip() or type(error).__name__


def describe_error(code, detail="", *, source=""):
    from moveit_msgs.msg import MoveItErrorCodes

    name = next(
        (
            key
            for key in dir(MoveItErrorCodes)
            if key.isupper() and getattr(MoveItErrorCodes, key) == code
        ),
        "UNKNOWN_ERROR",
    )
    reasons = {
        -1: "路径规划未通过",
        -2: "规划结果无效",
        -3: "环境变化使运动计划失效",
        -4: "控制器执行失败",
        -5: "传感器数据不可用",
        -6: "规划或执行等待超时",
        -7: "动作被取消或中断",
        -10: "起点处于碰撞状态",
        -11: "起点不满足路径约束",
        -12: "目标处于碰撞状态",
        -13: "目标不满足路径约束",
        -14: "目标约束不兼容",
        -15: "规划组名称无效",
        -16: "目标约束无效",
        -17: "机器人状态无效",
        -18: "机器人约束链接无效",
        -19: "对象名称无效",
        -21: "坐标变换失败",
        -22: "机器人状态已过期",
        -23: "传感器数据已过期",
        -24: "通信失败",
        -31: "目标没有有效的逆运动学解",
    }
    reason = (
        detail
        or reasons.get(code, "控制器返回未知错误")
        + "；未收到与本次请求匹配的详细诊断，请查看控制器日志"
    )
    return f"{reason}（{name}, code={code}" + (f"；来源 {source}" if source else "") + "）"


class ErrorPublisher:
    def __init__(self, node):
        from std_msgs.msg import String

        self.node, self.message_type = node, String
        self.publisher = node.create_publisher(String, "sequence_move_group/diagnostics", 64)
        self.lock = threading.Lock()
        self.durations = set()
        self.order = deque()

    def preview(self, request, response, error, started_ns):
        # This remains measured elapsed planning time, not an encoded error ID.
        # Avoid a same-duration collision among retained failures of this server.
        with self.lock:
            duration = time.monotonic_ns() - started_ns
            while duration in self.durations:
                duration = time.monotonic_ns() - started_ns
            self.durations.add(duration)
            self.order.append(duration)
            if len(self.order) > 256:
                self.durations.remove(self.order.popleft())
        response.planning_time = duration / 1e9
        self.publish(
            error,
            response.error_code.val,
            request=fingerprint(request),
            response=fingerprint(response),
        )

    def publish(self, error, code, **identity):
        self.publisher.publish(
            self.message_type(
                data=json.dumps(
                    dict(
                        schema=1,
                        **identity,
                        code=code,
                        message=exception_text(error),
                        source=self.node.get_fully_qualified_name(),
                    ),
                    ensure_ascii=False,
                )
            )
        )

    def close(self):
        self.node.destroy_publisher(self.publisher)


class ErrorSubscriber:
    def __init__(self, node, action):
        from std_msgs.msg import String

        self.node = node
        self.condition = threading.Condition()
        self.messages = deque(maxlen=128)
        self.previews = deque(maxlen=32)
        self.subscription = node.create_subscription(
            String, action + "/diagnostics", self.receive, 64
        )

    def receive(self, message):
        try:
            record = json.loads(message.data)
            if record.get("schema") != 1 or not isinstance(record.get("message"), str):
                return
            with self.condition:
                self.messages.append(record)
                self.condition.notify_all()
        except (ValueError, TypeError, AttributeError):
            return

    def lookup(self, code, *, timeout=0.5, **identity):
        deadline = time.monotonic() + timeout
        with self.condition:
            while True:
                records = [
                    r
                    for r in self.messages
                    if r.get("code") == code and all(r.get(k) == v for k, v in identity.items())
                ]
                if records:
                    details = {(r["message"], r.get("source", "")) for r in records}
                    if len(details) == 1:
                        message, source = details.pop()
                        return describe_error(code, message, source=source)
                    return describe_error(code, "诊断记录不唯一，无法确定本次失败原因")
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return describe_error(code)
                self.condition.wait(remaining)

    def preview(self, request, response):
        text = self.lookup(
            response.error_code.val, request=fingerprint(request), response=fingerprint(response)
        )
        with self.condition:
            self.previews.append((response, text))

    def describe_preview(self, response):
        with self.condition:
            return next(
                (text for saved, text in self.previews if saved is response),
                describe_error(response.error_code.val),
            )

    def close(self):
        self.node.destroy_subscription(self.subscription)
