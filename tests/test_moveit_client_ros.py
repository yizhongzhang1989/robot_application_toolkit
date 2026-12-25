"""Actual standard MoveIt services/actions in isolated DDS, without a robot."""

import os
import threading
import time
import uuid
from types import SimpleNamespace

import pytest

pytest.importorskip("moveit_msgs.action")

import rclpy
from action_msgs.msg import GoalStatus
from moveit_msgs.action import MoveGroupSequence
from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.srv import GetMotionSequence
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.context import Context
from rclpy.executors import MultiThreadedExecutor
from robot_application_toolkit.motion_sequence import CartesianSegment, CartesianSequence
from robot_application_toolkit.moveit_client import MoveItSequenceClient

pytestmark = pytest.mark.skipif(
    os.environ.get("ROBOT_TEST_ROS") != "1", reason="Explicit isolated DDS required"
)


def request():
    return CartesianSequence(
        "arm",
        "base_link",
        "tcp",
        ("a", "b", "c"),
        (0, 0, 0),
        (CartesianSegment((0.1, 0.2, 0.3), (0, 0, 0, 1), 0.5, 0.3),),
    ).message()


@pytest.fixture
def transport():
    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
    assert int(os.environ["ROS_DOMAIN_ID"]) not in (0, 42, 187)
    context = Context()
    rclpy.init(context=context)
    namespace = "/sequence_test_" + uuid.uuid4().hex[:8]
    server_node = rclpy.create_node("move_group", namespace=namespace, context=context)
    client_node = rclpy.create_node("task", namespace=namespace, context=context)
    group = ReentrantCallbackGroup()
    state = SimpleNamespace(
        requests=[],
        admitted=[],
        started=[],
        cancelled=[],
        done=threading.Event(),
        allow_admission=threading.Event(),
        reject=False,
    )
    state.allow_admission.set()

    def preview(req, response):
        state.requests.append(req.request)
        response.response.error_code.val = MoveItErrorCodes.SUCCESS
        response.response.sequence_start = req.request.items[0].req.start_state
        return response

    def accept(goal):
        state.admitted.append(goal)
        if not state.allow_admission.wait(3):
            return GoalResponse.REJECT
        return GoalResponse.REJECT if state.reject else GoalResponse.ACCEPT

    def execute(handle):
        state.started.append(bytes(handle.goal_id.uuid))
        handle.publish_feedback(MoveGroupSequence.Feedback(state="MONITOR"))
        result = MoveGroupSequence.Result()
        deadline = time.monotonic() + 4
        while not state.done.wait(0.01):
            if handle.is_cancel_requested:
                state.cancelled.append(bytes(handle.goal_id.uuid))
                result.response.error_code.val = MoveItErrorCodes.PREEMPTED
                handle.canceled()
                return result
            if time.monotonic() > deadline:
                result.response.error_code.val = MoveItErrorCodes.CONTROL_FAILED
                handle.abort()
                return result
        result.response.error_code.val = MoveItErrorCodes.SUCCESS
        handle.succeed()
        return result

    service = server_node.create_service(
        GetMotionSequence, "plan_sequence_path", preview, callback_group=group
    )
    server = ActionServer(
        server_node,
        MoveGroupSequence,
        "sequence_move_group",
        execute,
        goal_callback=accept,
        cancel_callback=lambda _: CancelResponse.ACCEPT,
        callback_group=group,
    )
    executor = MultiThreadedExecutor(num_threads=4, context=context)
    executor.add_node(server_node)
    executor.add_node(client_node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    client = MoveItSequenceClient(
        client_node,
        planning_service=namespace + "/plan_sequence_path",
        sequence_action=namespace + "/sequence_move_group",
    )
    try:
        assert client.ready(4)
        yield client, state
    finally:
        state.allow_admission.set()
        state.done.set()
        for receipt in client.receipts:
            receipt.wait(4) if not state.reject else None
        client.close()
        executor.shutdown(timeout_sec=4)
        thread.join(4)
        assert not thread.is_alive()
        server.destroy()
        server_node.destroy_service(service)
        client_node.destroy_node()
        server_node.destroy_node()
        context.shutdown()


def test_preview_is_read_only_and_execution_sends_one_frozen_request(transport):
    client, state = transport
    message = request()
    response = client.preview(message)
    assert response.error_code.val == MoveItErrorCodes.SUCCESS
    assert state.requests == [message]
    assert not state.admitted and not state.started
    receipt = client.execute(message)
    message.items[0].req.max_velocity_scaling_factor = 1.0
    with pytest.raises(TimeoutError, match="unknown"):
        receipt.wait(0.05)
    with pytest.raises(RuntimeError, match="Unresolved"):
        client.close()
    state.done.set()
    result = receipt.wait(3)
    assert result.status == GoalStatus.STATUS_SUCCEEDED
    assert result.result.response.error_code.val == MoveItErrorCodes.SUCCESS
    assert len(state.admitted) == len(state.started) == 1
    assert state.admitted[0].request.items[0].req.max_velocity_scaling_factor == 0.5
    assert not state.admitted[0].planning_options.replan
    assert not state.admitted[0].planning_options.look_around


def test_cancel_late_admission_retains_uuid_and_does_not_resubmit(transport):
    client, state = transport
    state.allow_admission.clear()
    receipt = client.execute(request())
    with pytest.raises(TimeoutError):
        receipt.wait(0.05)
    receipt.cancel()
    state.allow_admission.set()
    result = receipt.wait(3)
    assert result.status == GoalStatus.STATUS_CANCELED
    assert result.result.response.error_code.val == MoveItErrorCodes.PREEMPTED
    assert len(state.admitted) == len(state.started) == 1
    assert state.cancelled == [uuid.UUID(hex=receipt.id).bytes]


def test_rejected_goal_never_runs_or_falls_back(transport):
    client, state = transport
    state.reject = True
    receipt = client.execute(request())
    with pytest.raises(RuntimeError, match="rejected"):
        receipt.wait(3)
    assert len(state.admitted) == 1 and not state.started


def test_cancel_targets_only_the_original_goal(transport):
    client, state = transport
    first, second = client.execute(request()), client.execute(request())
    with pytest.raises(TimeoutError):
        first.wait(0.05)
    first.cancel()
    assert first.wait(3).status == GoalStatus.STATUS_CANCELED
    with pytest.raises(TimeoutError):
        second.wait(0.05)
    state.done.set()
    assert second.wait(3).status == GoalStatus.STATUS_SUCCEEDED
    assert len(state.started) == 2
    assert state.cancelled == [uuid.UUID(hex=first.id).bytes]


def test_middleware_error_after_send_can_query_original_uuid(transport, monkeypatch):
    client, state = transport
    send = client.action.send_goal_async

    def lost_reply(*args, **kwargs):
        send(*args, **kwargs)
        raise RuntimeError("Lost local send receipt")

    monkeypatch.setattr(client.action, "send_goal_async", lost_reply)
    receipt = client.execute(request())
    assert receipt.error and receipt.admission is None
    deadline = time.monotonic() + 3
    while not state.started and time.monotonic() < deadline:
        time.sleep(0.01)
    assert state.started == [uuid.UUID(hex=receipt.id).bytes]
    receipt.cancel()
    result = receipt.wait(3)
    assert result.status == GoalStatus.STATUS_CANCELED
    assert len(state.admitted) == len(state.started) == 1
