"""Geometric requirements for native-arc, uninterrupted feature transfers."""

import math

import pytest
from robot_application_toolkit.circular_path import CircularArc
from robot_calibration_ros.tcp_verification.geometry import cartesian_route
from robot_calibration_ros.tcp_verification.recipe import DEFAULTS
from robot_calibration_ros.tcp_verification.rounded import rounded_route, sampled_route


def board(points, distance=0):
    return dict(
        reference=dict(xyz=points),
        targets=[dict(index=i, point_m=p) for i, p in enumerate(points)],
        visit_speeds=DEFAULTS["speeds"],
        visit_accelerations=DEFAULTS["accelerations"],
        point_distance_mm=distance,
    )


def tangent(a, step, at_end):
    if step["interpolation"] == "Arc":
        return CircularArc.through(a, step["via_m"], step["tcp_m"]).tangent(int(at_end))
    d = [b - x for x, b in zip(a, step["tcp_m"])]
    n = math.sqrt(sum(x * x for x in d))
    return [x / n for x in d]


@pytest.mark.parametrize("separation", [0.0066, 0.022, 0.0286, 0.06, 0.12, 0.24])
@pytest.mark.parametrize("distance", [-3, 0, 2])
def test_tangent_upper_arch_reaches_height_and_protects_lower_halves(separation, distance):
    home = [0.25, -0.02, 0.08]
    fixture = board([[0.27, 0, 0.02], [0.27 + separation, 0, 0.0204]], distance)
    orientation = [0, 0, 0, 1]
    steps = rounded_route(fixture, home, orientation)
    original = cartesian_route(fixture, home, orientation)
    nominal = [s["tcp_m"] for s in original if s["phase"] == "position"]
    assert [s["tcp_m"] for s in steps if s["phase"] == "position"] == nominal
    previous, last_tangent, last_phase = home, None, None
    for s in steps:
        current = tangent(previous, s, False)
        if last_tangent is not None and last_phase != "position":
            assert current == pytest.approx(last_tangent, abs=2e-10)
        assert s["cp"] == (0 if s["phase"] == "position" or s is steps[-1] else 100)
        if s["phase"] in ("position", "lift"):
            assert previous[:2] == pytest.approx(s["tcp_m"][:2])
            p = s["tcp_m"] if s["phase"] == "position" else previous
            upper = previous[2] if s["phase"] == "position" else s["tcp_m"][2]
            assert upper >= (p[2] + home[2]) / 2 - 1e-10
        last_tangent = tangent(previous, s, True)
        last_phase, previous = s["phase"], s["tcp_m"]
    position_indices = [i for i, s in enumerate(steps) if s["phase"] == "position"]
    a, b = position_indices
    upper_steps = steps[a + 2 : b]
    points = sampled_route(steps[a + 1]["tcp_m"], upper_steps)
    assert max(p[2] for p in points) == pytest.approx(home[2], abs=1e-10)
    assert min(p[2] for p in points) >= max((p[2] + home[2]) / 2 for p in nominal) - 1e-10
    assert steps[-1]["tcp_m"] == home
    assert all(s["orientation"] == orientation for s in steps)


def test_semicircle_is_a_single_arc_and_feature_ids_do_not_change():
    fixture = board([[0.25, 0, 0.02], [0.31, 0, 0.02]])
    steps = rounded_route(fixture, [0.24, -0.02, 0.08], [0, 0, 0, 1])
    visits = [i for i, s in enumerate(steps) if s["phase"] == "position"]
    arc_steps = steps[visits[0] + 2 : visits[1]]
    assert len(arc_steps) == 1
    assert arc_steps[0]["via_m"] == pytest.approx([0.28, 0, 0.08])


def test_rotated_plane_and_full_tool_orientation():
    fixture = board([[0.24, 0.1, 0.02], [0.23, 0.13, 0.02]])
    steps = rounded_route(fixture, [0.2, 0.14, 0.08], [0.5, 0.5, 0.5, 0.5])
    assert all(s["orientation"] == [0.5, 0.5, 0.5, 0.5] for s in steps)
    assert all(math.isfinite(v) for p in sampled_route([0.2, 0.14, 0.08], steps) for v in p)


def test_zero_xy_entry_and_return_are_vertical():
    fixture = board([[0.25, 0, 0.02]])
    steps = rounded_route(fixture, [0.25, 0, 0.08], [0, 0, 0, 1])
    assert [s["interpolation"] for s in steps] == ["MovL"] * 3
    assert [s["phase"] for s in steps] == ["position", "lift", "return"]


def test_arc_samples_are_measurement_independent_and_follow_order():
    arc = CircularArc.through([0, 0, 0], [1, 0, 1], [2, 0, 0])
    assert arc.radius == pytest.approx(1)
    assert arc.sweep == pytest.approx(math.pi)
    assert arc.point(0.5) == pytest.approx([1, 0, 1])
    assert arc.nearest([1, 0.003, 1]) == pytest.approx((0.5, 0.003))
    assert arc.nearest([0, 0, -1])[0] == 0
    with pytest.raises(ValueError):
        CircularArc.through([0, 0, 0], [1, 0, 0], [2, 0, 0])
