import math
from types import SimpleNamespace

import numpy as np
import pytest
from robot_application_toolkit.motion_planning import Plan, Planner


def model():
    return SimpleNamespace(
        names=["a", "b"],
        lower=np.array([-5.0, -5.0]),
        upper=np.array([5.0, 5.0]),
        velocity=np.array([10.0, 10.0]),
    )


def test_quintic_acceleration_peak_and_automatic_movej_duration():
    p = Plan(np.array([0.0, 2.0]), np.array([[0.0, 0.0], [1.0, -0.5]]))
    np.testing.assert_allclose(
        p.acceleration_peaks(), [10 / math.sqrt(3) / 4, 5 / math.sqrt(3) / 4]
    )
    limited = Planner(model(), max_acceleration=0.7).movej([0.0, 0.0], [1.0, -0.5])
    assert limited.duration == pytest.approx(math.sqrt(10 / math.sqrt(3) / 0.7))
    assert max(limited.acceleration_peaks()) <= 0.700000001
    assert Planner(model()).movej([0.0, 0.0], [1.0, -0.5]).duration == 0
    with pytest.raises(ValueError, match="acceleration"):
        Planner(model(), max_acceleration=0.7).movej([0.0, 0.0], [1.0, -0.5], duration=1)


def test_cubic_acceleration_checks_left_hand_knot_and_retimes_same_geometry():
    # First segment q=t^3 reaches acceleration 6 immediately before the knot;
    # the next segment starts with acceleration zero. A knot-only query loses it.
    p = Plan(
        np.array([0.0, 1.0, 2.0]),
        np.array([[0.0, 0.0], [1.0, 0.2], [4.0, 0.2]]),
        np.array([[0.0, 0.0], [3.0, 0.0], [3.0, 0.0]]),
    )
    assert p.acceleration_peaks()[0] == pytest.approx(6.0)
    bounded = Planner(model(), max_velocity=2.0, max_acceleration=0.5)
    with pytest.raises(ValueError, match="acceleration"):
        bounded.validate(p)
    timed = bounded.validate(p, retime=True)
    factor = timed.duration / p.duration
    assert factor == pytest.approx(math.sqrt(12) * 1.01)
    assert max(timed.acceleration_peaks()) < 0.5
    for phase in np.linspace(0, 1, 101):
        q, v = p.sample(p.duration * phase)
        actual_q, actual_v = timed.sample(timed.duration * phase)
        np.testing.assert_allclose(actual_q, q, atol=1e-12)
        np.testing.assert_allclose(actual_v * factor, v, atol=1e-12)
        assert max(abs(actual_v)) <= 2.0
    assert timed.timing["original_duration_s"] == 2.0
    assert timed.timing["acceleration_peak_before_rad_s2"][0] == pytest.approx(6.0)


@pytest.mark.parametrize("value", [True, 0.0, -1.0, float("nan"), float("inf")])
def test_acceleration_limit_rejects_invalid_values(value):
    with pytest.raises(ValueError, match="max_acceleration"):
        Planner(model(), max_acceleration=value)


def test_acceleration_limit_does_not_hide_position_or_explicit_timing_errors():
    bounded = Planner(model(), max_acceleration=0.5)
    with pytest.raises(ValueError, match="joint limits"):
        bounded.validate(
            Plan(np.array([0.0, 1.0]), np.array([[0.0, 0.0], [6.0, 0.0]])), retime=True
        )
    with pytest.raises(ValueError, match="acceleration"):
        bounded.trajectory([0.0, 0.0], [{"time_from_start": 0.1, "positions": [1.0, 0.0]}])
    p = Plan(np.array([0.0, 2.0]), np.array([[0.0, 0.0], [0.01, 0.0]]))
    assert bounded.validate(p, retime=True).duration == 2.0
    assert p.timing["scale"] == 1.0
