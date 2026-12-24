"""Shared M1 readiness is independent of the client that enabled it."""

import sys
from types import SimpleNamespace

import pytest
from robot_calibration_ros.point_capture import require_idle


@pytest.fixture
def ready(monkeypatch):
    # Device setup validation belongs to dobot_control; exercise only the
    # reusable observer's readiness/release contract without that optional SDK.
    monkeypatch.setitem(
        sys.modules, "dobot_control.wide", SimpleNamespace(setup_issue=lambda _: "")
    )
    return dict(
        backend="hardware",
        read_only=False,
        connected=True,
        errors=[],
        enabled=True,
        mode="idle",
        device_mode="idle",
        feedback_age=0.01,
        command_ready=True,
        ros2_control=dict(armed=True, claimed=True, stopping=False),
        frames=dict(tcp=dict(active="flange")),
    )


def test_shared_ready_state_does_not_count_as_released(ready):
    require_idle(ready, released=None)
    require_idle(ready, released=False)
    with pytest.raises(RuntimeError):
        require_idle(ready, released=True)
    ready.update(command_ready=False, ros2_control=dict(armed=False, claimed=False, stopping=False))
    require_idle(ready, released=None)
    require_idle(ready, released=True)
    with pytest.raises(RuntimeError):
        require_idle(ready, released=False)


@pytest.mark.parametrize(
    "change",
    [
        dict(motion=True),
        dict(drag=True),
        dict(enabled=False),
        dict(command_ready=False),
        dict(errors=["alarm"]),
    ],
)
def test_observer_still_rejects_unavailable_ready_drive(ready, change):
    with pytest.raises(RuntimeError):
        require_idle(dict(ready, **change), released=None)


def test_stopping_cannot_be_observed_as_idle(ready):
    ready["ros2_control"]["stopping"] = True
    with pytest.raises(RuntimeError):
        require_idle(ready, released=None)
