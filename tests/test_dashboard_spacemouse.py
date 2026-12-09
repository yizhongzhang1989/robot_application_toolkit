"""Input freshness and source changes, with deterministic clocks and no ROS runtime."""

import math
import sys
from types import SimpleNamespace as NS

import pytest
from robot_application_toolkit.dashboard_spacemouse import SpaceMouseInput


@pytest.fixture
def input_device(monkeypatch):
    # Only subscription construction is replaced; the safety gate is production code.
    monkeypatch.setitem(
        sys.modules,
        "rclpy.qos",
        NS(
            QoSProfile=lambda **kw: kw,
            DurabilityPolicy=NS(VOLATILE=0),
            ReliabilityPolicy=NS(BEST_EFFORT=0),
        ),
    )
    monkeypatch.setitem(sys.modules, "sensor_msgs.msg", NS(Joy=object))
    clock = NS(time=100.0)
    monkeypatch.setattr(
        "robot_application_toolkit.dashboard_spacemouse.time.monotonic", lambda: clock.time
    )
    publishers = [NS(endpoint_gid=[1])]
    node = NS(
        get_clock=lambda: NS(now=lambda: NS(nanoseconds=int(clock.time * 1e9))),
        get_publishers_info_by_topic=lambda topic: publishers,
        create_subscription=lambda *args: None,
    )
    device = SpaceMouseInput(node)

    def send(axes=None, age=0.0):
        clock.time += 0.02
        stamp = clock.time - age
        device.receive(
            NS(
                header=NS(stamp=NS(sec=int(stamp), nanosec=int((stamp % 1) * 1e9))),
                axes=[0.0] * 6 if axes is None else axes,
                buttons=[],
            )
        )
        return device.snapshot()

    return device, clock, publishers, send


def test_read_only_detection_centering_and_vector_speed_limits(input_device):
    device, _, _, send = input_device
    assert not device.snapshot()["available"]
    sample = send([1.0] * 6)
    assert sample["available"] and not sample["neutral"]
    assert sample["linear"] + sample["angular"] == [0.0] * 6
    assert send()["neutral"]
    sample = send([2.0, -2.0, 2.0, -2.0, 2.0, -2.0])
    assert math.hypot(*sample["linear"]) == pytest.approx(0.02)
    assert math.hypot(*sample["angular"]) == pytest.approx(0.1)
    assert sample["linear"][1] < 0 and sample["angular"][0] < 0
    assert send([0.05] * 6)["linear"] == [0.0] * 3


@pytest.mark.parametrize(
    "axes,age",
    [
        ([float("nan")] * 6, 0),
        ([0.0] * 5, 0),
        ([0.0] * 6, 0.2),
        ([0.0] * 6, -0.1),
        ([0.0] * 6, 0.02),
    ],
)
def test_invalid_or_nonadvancing_samples_invalidate_previous_good_input(input_device, axes, age):
    _, _, _, send = input_device
    old = send()
    invalid = send(axes, age)
    assert not invalid["available"] and invalid["source"] != old["source"]
    assert invalid["linear"] + invalid["angular"] == [0.0] * 6
    recovered = send([1.0] * 6)
    assert recovered["available"] and not recovered["neutral"]
    assert recovered["linear"] == [0.0] * 3  # Recovery requires centering again.
    assert recovered["source"] != old["source"]  # A browser must end its old stream.


def test_timeout_includes_source_age_and_survives_unobserved_recovery(input_device):
    device, clock, _, send = input_device
    before = send(age=0.1)
    clock.time += 0.06
    assert not device.snapshot()["available"]
    after = send()
    assert after["available"] and after["source"] != before["source"]
    clock.time += 0.2  # No HTTP poll during the gap; receive must detect it as well.
    recovered = send()
    assert recovered["source"] != after["source"]


def test_publisher_loss_conflict_and_replacement_change_generation(input_device):
    device, _, publishers, send = input_device
    previous = send()
    publishers.append(NS(endpoint_gid=[2]))
    assert not send()["available"]
    publishers.pop(0)
    replaced = send()
    assert replaced["available"] and replaced["source"] != previous["source"]
    publishers.clear()
    assert not device.snapshot()["available"]
