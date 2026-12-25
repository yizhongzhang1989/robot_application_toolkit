"""MoveIt sequence planning/actions; one submission, standard UUID cancellation.

The caller owns and spins the ROS node. No enable, lease, driver, HTTP fallback,
or robot-specific operation is hidden in this transport. A result timeout leaves
the original receipt live and queryable; it must never trigger resubmission.
"""

import copy
import threading
import uuid

from .sequence_errors import ErrorSubscriber


def _result(future, timeout, pulse=None):
    import time

    ready = threading.Event()
    future.add_done_callback(lambda _: ready.set())
    deadline = time.monotonic() + timeout
    while not ready.is_set():
        if pulse is not None:
            pulse()
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError("ROS result is still unknown; retain the original goal receipt")
        ready.wait(min(remaining, 0.1))
    return future.result()


class SequenceReceipt:
    """One action UUID, including admission that has not yet been acknowledged."""

    def __init__(self, owner, goal_id):
        self.owner, self.goal_id = owner, goal_id
        self._lock = threading.RLock()
        self.admission = None
        self.handle = None
        self.completion = None
        self.cancel_requested = False
        self.cancel_reply = None
        self.error = None
        self.feedback = []

    @property
    def id(self):
        return uuid.UUID(bytes=bytes(self.goal_id.uuid)).hex

    def _feedback(self, response):
        with self._lock:
            self.feedback.append(response.feedback.state)
            # States are diagnostic labels, never physical completion evidence.
            del self.feedback[:-32]

    def heartbeat(self):
        """Keep this producer alive while its task is actively supervising it."""
        with self._lock:
            if not self.cancel_requested:
                self.owner.heartbeat.publish(self.goal_id)

    def _admitted(self, future):
        with self._lock:
            try:
                self.handle = future.result()
                if self.handle.accepted:
                    if self.completion is None:
                        self.completion = self.handle.get_result_async()
                    if self.cancel_requested:
                        # A cancel sent while admission was unknown may have
                        # arrived before the goal. Cancel this late acceptance,
                        # without ever sending a second motion goal.
                        self.cancel_reply = self.handle.cancel_goal_async()
            except Exception as exc:
                self.error = exc

    def wait(self, timeout):
        """Observe the original admission and terminal result; never resend."""
        import time

        deadline = time.monotonic() + timeout
        if self.admission is None:
            from moveit_msgs.action import MoveGroupSequence

            with self._lock:
                if self.completion is None or (
                    self.completion.done() and self.completion.result().status == 0
                ):
                    query = MoveGroupSequence.Impl.GetResultService.Request(goal_id=self.goal_id)
                    self.completion = self.owner.result_client.call_async(query)
                future = self.completion
            return _result(future, timeout, self.heartbeat)
        handle = _result(self.admission, timeout, self.heartbeat)
        with self._lock:
            if self.error:
                raise self.error
            if not handle.accepted:
                raise RuntimeError(
                    "MoveIt sequence goal rejected：控制器未接收此动作，未启动运动；"
                    "标准动作接收响应未提供拒绝详情（控制器忙、正在退出或请求选项无效时会拒绝）"
                )
            # Future callbacks can be scheduled just after wait wakes up.
            if self.completion is None:
                self.handle = handle
                self.completion = handle.get_result_async()
            future = self.completion
        return _result(future, max(0.0, deadline - time.monotonic()), self.heartbeat)

    def cancel(self):
        """Request cancellation of this UUID, even if admission ACK is missing.

        Acceptance of cancel is not proof of a stopped robot. The caller must
        inspect the original action's terminal result and measured hold state.
        """
        from action_msgs.srv import CancelGoal

        with self._lock:
            self.cancel_requested = True
            if self.handle is not None:
                if not self.handle.accepted:
                    return None
                self.cancel_reply = self.handle.cancel_goal_async()
            else:
                request = CancelGoal.Request()
                request.goal_info.goal_id = self.goal_id
                # Nonzero UUID, zero timestamp: this goal only, never all goals.
                self.cancel_reply = self.owner.cancel_client.call_async(request)
            return self.cancel_reply

    def failure_reason(self, result):
        return self.owner.errors.lookup(result.result.response.error_code.val, goal_id=self.id)


class MoveItSequenceClient:
    def __init__(self, node, *, planning_service, sequence_action):
        from action_msgs.srv import CancelGoal
        from moveit_msgs.action import MoveGroupSequence
        from moveit_msgs.srv import GetMotionSequence
        from rclpy.action import ActionClient
        from rclpy.validate_full_topic_name import validate_full_topic_name
        from unique_identifier_msgs.msg import UUID

        for endpoint in (planning_service, sequence_action):
            validate_full_topic_name(endpoint)
            if not endpoint.startswith("/") or endpoint == "/":
                raise ValueError("MoveIt endpoints must be absolute ROS names")
        self.node = node
        self.errors = ErrorSubscriber(node, sequence_action)
        self.planner = node.create_client(GetMotionSequence, planning_service)
        self.action = ActionClient(node, MoveGroupSequence, sequence_action)
        self.cancel_client = node.create_client(
            CancelGoal, sequence_action + "/_action/cancel_goal"
        )
        self.result_client = node.create_client(
            MoveGroupSequence.Impl.GetResultService, sequence_action + "/_action/get_result"
        )
        self.heartbeat = node.create_publisher(UUID, sequence_action + "/heartbeat", 1)
        self._closed = False
        self.receipts = []

    def ready(self, timeout=2.0):
        import time

        deadline = time.monotonic() + timeout
        return self.planner.wait_for_service(timeout_sec=timeout) and self.action.wait_for_server(
            timeout_sec=max(0.0, deadline - time.monotonic())
        )

    def preview(self, request, timeout=10.0):
        """A standard read-only GetMotionSequence call; no execution fallback."""
        from moveit_msgs.srv import GetMotionSequence

        if self._closed or not self.planner.service_is_ready():
            raise RuntimeError("MoveIt sequence planning service unavailable")
        future = self.planner.call_async(GetMotionSequence.Request(request=copy.deepcopy(request)))
        response = _result(future, timeout).response
        if response.error_code.val != 1:
            self.errors.preview(request, response)
        return response

    def preview_failure(self, response):
        return self.errors.describe_preview(response)

    def execute(self, request):
        """Submit the frozen request exactly once and retain its UUID immediately."""
        from moveit_msgs.action import MoveGroupSequence
        from unique_identifier_msgs.msg import UUID

        if self._closed or not self.action.server_is_ready():
            raise RuntimeError("MoveIt sequence action unavailable; no goal was sent")
        goal = MoveGroupSequence.Goal(request=copy.deepcopy(request))
        goal.planning_options.plan_only = False
        goal.planning_options.look_around = False
        goal.planning_options.replan = False
        receipt = SequenceReceipt(self, UUID(uuid=list(uuid.uuid4().bytes)))
        self.receipts.append(receipt)
        try:
            receipt.admission = self.action.send_goal_async(
                goal, feedback_callback=receipt._feedback, goal_uuid=receipt.goal_id
            )
            receipt.admission.add_done_callback(receipt._admitted)
        except Exception as exc:
            # Conservatively retain the UUID even if the middleware raised
            # while sending. The same standard cancel endpoint remains usable.
            receipt.error = exc
        return receipt

    def close(self):
        """Release transport only after all submitted goals have terminal receipts.

        Do not hide an unresolved command by destroying its only observer.
        Cancelling and proving a hold belongs to the task's explicit cleanup.
        """
        from action_msgs.msg import GoalStatus

        for receipt in self.receipts:
            with receipt._lock:
                if receipt.handle is not None and not receipt.handle.accepted:
                    continue
                done = receipt.completion
                if done is None or not done.done():
                    raise RuntimeError(
                        f"Unresolved motion goal {receipt.id}; cancel and observe it"
                    )
                result = done.result()
                if result.status not in (
                    GoalStatus.STATUS_SUCCEEDED,
                    GoalStatus.STATUS_CANCELED,
                    GoalStatus.STATUS_ABORTED,
                ):
                    raise RuntimeError(f"Unknown terminal state for motion goal {receipt.id}")
        if not self._closed:
            self._closed = True
            self.action.destroy()
            self.node.destroy_client(self.planner)
            self.node.destroy_client(self.cancel_client)
            self.node.destroy_client(self.result_client)
            self.node.destroy_publisher(self.heartbeat)
            self.errors.close()
