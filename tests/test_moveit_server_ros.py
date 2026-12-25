"""Action lifecycle against the real standard ROS server, without hardware."""

import os
import threading
import time
import uuid
from contextlib import contextmanager
from types import SimpleNamespace

import pytest

pytest.importorskip("moveit_msgs.action")

import rclpy
from action_msgs.msg import GoalStatus
from moveit_msgs.msg import MotionSequenceResponse, MoveItErrorCodes
from rclpy.context import Context
from rclpy.executors import MultiThreadedExecutor
from robot_application_toolkit.moveit_client import MoveItSequenceClient
from robot_application_toolkit.moveit_server import MoveItSequenceServer
from test_moveit_client_ros import request
from unique_identifier_msgs.msg import UUID

pytestmark = pytest.mark.skipif(os.getenv("ROBOT_TEST_ROS") != "1", reason="isolated DDS only")


class Provider:
    def __init__(self):
        self.starts = self.holds = 0
        self.done = threading.Event()
        self.started = threading.Event()
        self.hold_fails = False

    def prepare(self, message):
        assert message.items
        response = MotionSequenceResponse()
        response.error_code.val = MoveItErrorCodes.SUCCESS
        return SimpleNamespace(response=response)

    @contextmanager
    def execution(self, prepared, goal_id, check):
        check()
        self.starts += 1
        self.started.set()
        try:
            yield self
        finally:
            self.holds += 1
            if self.hold_fails:
                raise RuntimeError("No measured hold acknowledgement")

    def poll(self):
        return "succeeded" if self.done.is_set() else "running"


@pytest.fixture
def pair():
    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
    assert int(os.environ["ROS_DOMAIN_ID"]) not in (0, 42, 187)
    context = Context()
    rclpy.init(context=context)
    namespace = "/sequence_provider_" + uuid.uuid4().hex[:8]
    node = rclpy.create_node("move_group", namespace=namespace, context=context)
    consumer = rclpy.create_node("verification", context=context)
    provider = Provider()
    server = MoveItSequenceServer(node, provider, heartbeat_timeout=0.25)
    executor = MultiThreadedExecutor(num_threads=4, context=context)
    executor.add_node(node)
    executor.add_node(consumer)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    client = MoveItSequenceClient(
        consumer,
        planning_service=namespace + "/plan_sequence_path",
        sequence_action=namespace + "/sequence_move_group",
    )
    try:
        assert client.ready(3)
        yield client, provider, server
    finally:
        provider.done.set()
        for receipt in client.receipts:
            try:
                receipt.wait(3)
            except RuntimeError as exc:
                assert "rejected" in str(exc)
        client.close()
        server.retire()
        executor.shutdown(timeout_sec=3)
        thread.join(3)
        assert not thread.is_alive()
        server.close()
        consumer.destroy_node()
        node.destroy_node()
        context.shutdown()


@pytest.mark.parametrize(
    "outcome", ["complete", "cancel", "heartbeat", "failed_hold", "busy", "shutdown"]
)
def test_terminal_result_follows_provider_hold_and_never_restarts(pair, outcome):
    client, provider, server = pair
    assert client.preview(request()).error_code.val == MoveItErrorCodes.SUCCESS
    assert not provider.starts and not provider.holds
    receipt = client.execute(request())
    assert provider.started.wait(1)
    if outcome == "busy":
        other = client.execute(request())
        with pytest.raises(RuntimeError, match="rejected"):
            other.wait(1)
    if outcome in ("complete", "busy"):
        provider.done.set()
    elif outcome == "shutdown":
        server.retire()
    elif outcome in ("cancel", "failed_hold"):
        provider.hold_fails = outcome == "failed_hold"
        receipt.cancel()
    else:
        # A different UUID cannot keep the original producer alive.
        for _ in range(8):
            client.heartbeat.publish(UUID(uuid=list(uuid.uuid4().bytes)))
            time.sleep(0.05)
    result = receipt.wait(2)
    expected = (
        GoalStatus.STATUS_SUCCEEDED
        if outcome in ("complete", "busy")
        else GoalStatus.STATUS_CANCELED
        if outcome == "cancel"
        else GoalStatus.STATUS_ABORTED
    )
    assert result.status == expected
    assert provider.starts == provider.holds == 1
    assert server.idle.is_set()
    if outcome == "failed_hold":
        assert result.result.response.error_code.val == MoveItErrorCodes.CONTROL_FAILED
        assert "No measured hold acknowledgement" in receipt.failure_reason(result)
    elif outcome == "heartbeat":
        assert "Sequence producer heartbeat expired" in receipt.failure_reason(result)


def test_preview_details_are_bound_to_each_response_not_previous_failure(pair, monkeypatch):
    client, provider, _ = pair
    for detail in ("segment 9: joint2 outside [-1, 1]", "camera calibration changed"):

        def reject(_):
            raise ValueError(detail)

        monkeypatch.setattr(provider, "prepare", reject)
        response = client.preview(request())
        text = client.preview_failure(response)
        assert detail in text and "PLANNING_FAILED" in text
        if detail.startswith("segment"):
            old_response, old_text = response, text
    assert client.preview_failure(old_response) == old_text
    assert "segment 9" not in client.preview_failure(response)
    assert not provider.starts and not provider.holds


def test_concurrent_identical_preview_requests_keep_distinct_errors(pair, monkeypatch):
    from concurrent.futures import ThreadPoolExecutor

    client, provider, _ = pair
    barrier = threading.Barrier(2)
    lock = threading.Lock()
    errors = iter(("first failure", "second failure"))

    def reject(_):
        with lock:
            detail = next(errors)
        barrier.wait(3)
        raise RuntimeError(detail)

    monkeypatch.setattr(provider, "prepare", reject)
    with ThreadPoolExecutor(max_workers=2) as pool:
        futures = [pool.submit(client.preview, request()) for _ in range(2)]
        responses = [future.result(5) for future in futures]
    texts = [client.preview_failure(r) for r in responses]
    assert len({r.planning_time for r in responses}) == 2
    assert sum("first failure" in t for t in texts) == 1
    assert sum("second failure" in t for t in texts) == 1


def test_preview_transport_error_keeps_exception_type_when_message_is_empty(pair, monkeypatch):
    client, provider, _ = pair

    def reject(_):
        raise TimeoutError()

    monkeypatch.setattr(provider, "prepare", reject)
    response = client.preview(request())
    assert "TimeoutError" in client.preview_failure(response)


def test_late_heartbeat_cannot_revive_an_expired_producer(monkeypatch):
    server = MoveItSequenceServer.__new__(MoveItSequenceServer)
    server.lock = threading.RLock()
    server.active_id = uuid.uuid4().bytes
    server.deadline, server.timeout = 10.0, 0.75
    monkeypatch.setattr("robot_application_toolkit.moveit_server.time.monotonic", lambda: 10.1)
    server.pulse(UUID(uuid=list(server.active_id)))
    assert server.deadline == 10.0
