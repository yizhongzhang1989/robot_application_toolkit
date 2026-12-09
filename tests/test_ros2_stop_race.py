"""A concurrent hardware deactivation may satisfy an application stop request."""

from types import SimpleNamespace

import pytest
from robot_application_toolkit.ros2_control import Ros2ControlTransport


@pytest.mark.parametrize("still_active", [False, True])
def test_rejected_stop_is_success_only_if_fresh_list_confirms_inactive(still_active):
    transport = Ros2ControlTransport.__new__(Ros2ControlTransport)
    transport.trajectory_controller = "trajectory"
    transport.position_controller = "position"
    transport.list_client, transport.switch_client = object(), object()
    transport._List = SimpleNamespace(Request=lambda: None)
    transport._Switch = SimpleNamespace(
        Request=lambda: SimpleNamespace(STRICT=2, timeout=SimpleNamespace())
    )
    replies = [
        SimpleNamespace(controller=[SimpleNamespace(name="trajectory", state="active")]),
        SimpleNamespace(ok=False),
        SimpleNamespace(
            controller=[
                SimpleNamespace(name="trajectory", state="active" if still_active else "inactive")
            ]
        ),
    ]
    calls = []

    def call(client, request):
        calls.append(client)
        return replies.pop(0)

    transport.call = call
    if still_active:
        with pytest.raises(RuntimeError, match="rejected"):
            transport.select(None)
    else:
        transport.select(None)
    assert calls == [transport.list_client, transport.switch_client, transport.list_client]
    assert not replies
