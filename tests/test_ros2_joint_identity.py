"""Malformed or changing identity must not reinterpret a live joint stream."""

import json
import threading
from types import SimpleNamespace

import pytest
from robot_application_toolkit.ros2_control import Ros2ControlTransport


@pytest.mark.parametrize("count", [3, 6, 7])
def test_joint_identity_is_discovered_and_then_fixed(count):
    t = Ros2ControlTransport.__new__(Ros2ControlTransport)
    t.joint_names = ()
    t._data_lock = threading.Lock()
    t._data = {}
    t._received = 0.0
    names = [f"axis_{i}" for i in range(count)]
    data = dict(joint_names=names, positions=[0.1] * count)
    t._state(SimpleNamespace(data=json.dumps(data)))
    assert t.joint_names == tuple(names) and t._data["positions"] == [0.1] * count
    received = t._received
    for broken in (
        dict(data, joint_names=names[:-1]),
        dict(data, positions=[0.0] * (count + 1)),
        dict(data, joint_names=names[::-1]),
        dict(data, positions=[float("nan")] * count),
    ):
        t._state(SimpleNamespace(data=json.dumps(broken)))
        assert t._received == received
