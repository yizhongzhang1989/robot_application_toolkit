"""Standard MoveIt sequence endpoints around a controller-owned provider.

Providers own control, model validation, measured completion and confirmed hold.
The action layer never enables a robot or equates cancellation ACK with stopping.
"""

import threading
import time

from .sequence_errors import ErrorPublisher


class SequenceInterrupted(RuntimeError):
    pass


class MoveItSequenceServer:
    def __init__(self, node, provider, *, heartbeat_timeout=1.5):
        from moveit_msgs.action import MoveGroupSequence
        from moveit_msgs.srv import GetMotionSequence
        from rclpy.action import ActionServer, CancelResponse, GoalResponse
        from rclpy.callback_groups import ReentrantCallbackGroup
        from unique_identifier_msgs.msg import UUID

        if not 0.1 <= heartbeat_timeout <= 10:
            raise ValueError("Sequence watchdog timeout must be within 0.1..10 seconds")
        self.node, self.provider = node, provider
        self.timeout = heartbeat_timeout
        self.lock = threading.RLock()
        self.idle = threading.Event()
        self.idle.set()
        self.closed = False
        self.active_id = None
        self.errors = ErrorPublisher(node)
        self.deadline = 0.0
        group = ReentrantCallbackGroup()
        self._GoalResponse, self._CancelResponse = GoalResponse, CancelResponse
        self.service = node.create_service(
            GetMotionSequence, "plan_sequence_path", self.preview, callback_group=group
        )
        self.heartbeat = node.create_subscription(
            UUID, "sequence_move_group/heartbeat", self.pulse, 1, callback_group=group
        )
        self.action = ActionServer(
            node,
            MoveGroupSequence,
            "sequence_move_group",
            self.execute,
            goal_callback=self.accept,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=group,
        )

    def preview(self, request, response):
        from moveit_msgs.msg import MoveItErrorCodes

        started = time.monotonic_ns()
        try:
            if self.closed:
                raise RuntimeError("Sequence server is closing")
            prepared = self.provider.prepare(request.request)
            response.response = prepared.response
        except Exception as exc:
            self.node.get_logger().warning(f"Sequence preview rejected: {exc}")
            response.response.error_code.val = MoveItErrorCodes.PLANNING_FAILED
            self.errors.preview(request.request, response.response, exc, started)
        return response

    def accept(self, goal):
        from moveit_msgs.msg import PlanningOptions

        # No implicit scene changes, sensing motions, replanning or retries.
        expected = PlanningOptions(plan_only=goal.planning_options.plan_only)
        if goal.planning_options != expected or not goal.request.items:
            return self._GoalResponse.REJECT
        with self.lock:
            if self.closed or not self.idle.is_set():
                return self._GoalResponse.REJECT
            self.idle.clear()
        return self._GoalResponse.ACCEPT

    def pulse(self, message):
        with self.lock:
            now = time.monotonic()
            if (
                self.active_id is not None
                and bytes(message.uuid) == self.active_id
                and now < self.deadline
            ):
                self.deadline = now + self.timeout

    def check(self, goal):
        with self.lock:
            if self.closed:
                raise SequenceInterrupted("Sequence server is closing")
            if goal.is_cancel_requested:
                raise SequenceInterrupted("Sequence cancelled")
            if time.monotonic() >= self.deadline:
                raise SequenceInterrupted("Sequence producer heartbeat expired")

    def execute(self, goal):
        from moveit_msgs.action import MoveGroupSequence
        from moveit_msgs.msg import MoveItErrorCodes

        result = MoveGroupSequence.Result()
        stopped = False
        try:
            with self.lock:
                self.active_id = bytes(goal.goal_id.uuid)
                self.deadline = time.monotonic() + self.timeout
            self.check(goal)
            prepared = self.provider.prepare(goal.request.request)
            result.response = prepared.response
            self.check(goal)
            if not goal.request.planning_options.plan_only:
                # The context must confirm hold/release before returning, even
                # when admission fails partway through. It must raise if that
                # cannot be established. No success or cancelled result precedes it.
                with self.provider.execution(
                    prepared, self.active_id.hex(), lambda: self.check(goal)
                ) as run:
                    while True:
                        self.check(goal)
                        status = run.poll()
                        if status == "succeeded":
                            break
                        if status != "running":
                            raise RuntimeError(f"Sequence execution ended: {status}")
                        goal.publish_feedback(MoveGroupSequence.Feedback(state="MONITOR"))
                        time.sleep(0.02)
                stopped = True
            else:
                stopped = True  # Planning acquired no hardware execution context.
            self.check(goal)
            goal.succeed()
            result.response.error_code.val = MoveItErrorCodes.SUCCESS
        except SequenceInterrupted as exc:
            # A provider context suppressing/overriding this exception would
            # violate its contract. Normal context exit has confirmed stopping.
            stopped = True
            self.node.get_logger().warning(str(exc))
            if goal.is_cancel_requested:
                goal.canceled()
                result.response.error_code.val = MoveItErrorCodes.PREEMPTED
            else:
                goal.abort()
                result.response.error_code.val = MoveItErrorCodes.TIMED_OUT
            self.errors.publish(
                exc, result.response.error_code.val, goal_id=bytes(goal.goal_id.uuid).hex()
            )
        except Exception as exc:
            self.node.get_logger().error(f"Sequence failed (hold confirmed={stopped}): {exc}")
            goal.abort()
            result.response.error_code.val = MoveItErrorCodes.CONTROL_FAILED
            self.errors.publish(
                exc, result.response.error_code.val, goal_id=bytes(goal.goal_id.uuid).hex()
            )
        finally:
            with self.lock:
                self.active_id = None
                self.idle.set()
        return result

    def retire(self, timeout=5.0):
        """Reject new goals and finish hold while the owning executor still runs."""
        with self.lock:
            self.closed = True
        if not self.idle.wait(timeout):
            raise RuntimeError("Sequence server still has an unresolved execution")

    def close(self, timeout=5.0):
        """Dispose after retire() and shutdown of the owning executor.

        Destroying a subscription while its executor has a queued take can raise
        InvalidHandle in Humble. The node owner controls that lifecycle boundary.
        """
        self.retire(timeout)
        self.action.destroy()
        self.node.destroy_service(self.service)
        self.node.destroy_subscription(self.heartbeat)
        self.errors.close()
