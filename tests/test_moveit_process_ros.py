"""Separate ROS frontend lifecycle; synthetic provider, no hardware transport."""

import os
import signal
import threading
import uuid
from contextlib import contextmanager

import pytest

pytest.importorskip("moveit_msgs.action")

import rclpy
from action_msgs.msg import GoalStatus
from moveit_msgs.msg import MotionSequenceResponse
from rclpy.context import Context
from rclpy.executors import MultiThreadedExecutor
from robot_application_toolkit.motion_sequence import CartesianSequence
from robot_application_toolkit.moveit_client import MoveItSequenceClient
from robot_application_toolkit.moveit_process import ProcessSequenceServer
from test_moveit_client_ros import request

pytestmark = pytest.mark.skipif(os.getenv("ROBOT_TEST_ROS") != "1", reason="isolated DDS only")


class Prepared:
    @property
    def response(self):
        response = MotionSequenceResponse()
        response.error_code.val = 1
        return response


class Provider:
    def __init__(self):
        self.started, self.held, self.done = (threading.Event() for _ in range(3))
        self.starts = self.holds = 0
        self.fail_hold = False
        self.owner = None

    def profile(self):
        return dict(max_items=1024, pipeline="pilz_industrial_motion_planner")

    def prepare(self, sequence):
        assert isinstance(sequence, CartesianSequence)  # No ROS object crosses the pipe.
        return Prepared()

    @contextmanager
    def execution(self, prepared, goal_id, check):
        check()
        self.owner = threading.get_ident()
        self.starts += 1
        self.started.set()
        try:
            yield self
        finally:
            assert threading.get_ident() == self.owner
            self.holds += 1
            self.held.set()
            if self.fail_hold:
                raise RuntimeError("No measured hold acknowledgement")

    def poll(self):
        assert threading.get_ident() == self.owner
        return "succeeded" if self.done.is_set() else "running"


@pytest.mark.parametrize(
    "outcome",
    ["complete", "cancel", "heartbeat", "failed_hold", "lost_frontend", "stalled_frontend"],
)
def test_frontend_loss_or_cancel_holds_original_parent_context(outcome):
    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
    assert int(os.environ["ROS_DOMAIN_ID"]) not in (0, 42, 187)
    context = Context()
    rclpy.init(context=context)
    namespace = "/sequence_process_" + uuid.uuid4().hex[:8]
    node = rclpy.create_node("parent", namespace=namespace, context=context)
    consumer = rclpy.create_node("client", context=context)
    executor = MultiThreadedExecutor(num_threads=2, context=context)
    executor.add_node(consumer)
    thread = threading.Thread(target=executor.spin)
    thread.start()
    provider = Provider()
    server = ProcessSequenceServer(node, provider, heartbeat_timeout=0.4)
    client = MoveItSequenceClient(
        consumer,
        planning_service=namespace + "/plan_sequence_path",
        sequence_action=namespace + "/sequence_move_group",
    )
    try:
        assert client.ready(4)
        assert client.preview(request()).error_code.val == 1
        assert not provider.starts and not provider.holds
        receipt = client.execute(request())
        assert provider.started.wait(3)
        if outcome == "complete":
            provider.done.set()
        elif outcome in ("cancel", "failed_hold"):
            provider.fail_hold = outcome == "failed_hold"
            receipt.cancel()
        elif outcome == "lost_frontend":
            server.process.kill()
        elif outcome == "stalled_frontend":
            os.kill(server.process.pid, signal.SIGSTOP)
            try:
                assert provider.held.wait(2)
            finally:
                os.kill(server.process.pid, signal.SIGCONT)
        else:
            assert provider.held.wait(2)  # No UUID producer pulses.
        if outcome == "lost_frontend":
            assert provider.held.wait(2)
            with pytest.raises(TimeoutError):
                receipt.wait(0.2)
            # A dead ROS frontend cannot supply a result, even though the
            # independent owner proved hold. Preserve the unknown receipt.
            with pytest.raises(RuntimeError, match="Unresolved"):
                client.close()
        else:
            result = receipt.wait(3)
            expected = (
                GoalStatus.STATUS_SUCCEEDED
                if outcome == "complete"
                else GoalStatus.STATUS_CANCELED
                if outcome == "cancel"
                else GoalStatus.STATUS_ABORTED
            )
            assert result.status == expected
            if outcome == "failed_hold":
                assert "No measured hold acknowledgement" in receipt.failure_reason(result)
            client.close()
        assert provider.starts == provider.holds == 1
    finally:
        provider.done.set()
        server.retire()
        executor.shutdown(timeout_sec=3)
        thread.join(3)
        if outcome == "lost_frontend":
            client.action.destroy()  # Test transport teardown; no fabricated terminal result.
            consumer.destroy_publisher(client.heartbeat)
        server.close()
        consumer.destroy_node()
        node.destroy_node()
        context.shutdown()
