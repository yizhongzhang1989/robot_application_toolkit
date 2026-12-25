"""M1 adapter binds all curve geometry to the common verification recipe."""

import copy

import pytest

pytest.importorskip("dobot_control")
from dobot_control import curved, model, point, wide
from robot_calibration_ros.tcp_verification.adapters.m1.curve_request import (
    preview,
    segments_for,
    waypoint,
)
from robot_calibration_ros.tcp_verification.adapters.m1.scara_board import route, tip_position
from robot_calibration_ros.tcp_verification.node import Rehearsal
from robot_calibration_ros.tcp_verification.recipe import DEFAULTS, recipe


def fixture():
    start = model.ik(model.pose(0.27, 0.19, 0.11, 1), [0.1, 1, 0.11, -0.1])
    tool = [0.003, -0.002, -0.06]
    home = tip_position(start, tool)
    points = [
        [home[0] - 0.03, home[1] + 0.01, home[2] - 0.025],
        [home[0] - 0.01, home[1] + 0.01, home[2] - 0.0248],
    ]
    board = dict(
        reference=dict(xyz=points),
        targets=[dict(index=i, point_m=p) for i, p in enumerate(points)],
        tilt_deg=0.5,
        path_mode="rounded",
        point_distance_mm=-1,
        visit_speeds=DEFAULTS["speeds"],
        visit_accelerations=DEFAULTS["accelerations"],
    )
    return start, tool, board


def test_offset_tool_route_preserves_both_via_and_target_in_native_wire_plan():
    start, tool, board = fixture()
    steps = route(board, start, tool, position_only=True)
    assert [s["index"] for s in steps if s["phase"] == "position"] == [0, 1]
    segments = segments_for(steps)
    moves = curved.plan(start, segments, wide.MODEL_WORKSPACE)
    for step, move in zip(steps, moves):
        assert tip_position(move.target, tool) == pytest.approx(step["tcp_m"], abs=1e-10)
        if "via_positions" in step:
            assert tip_position(step["via_positions"], tool) == pytest.approx(
                step["via_m"], abs=1e-10
            )
    assert model.near(moves[-1].target, start, [1e-8] * 4)


@pytest.mark.parametrize("position_only", [False, True])
def test_legacy_route_keeps_native_order_without_phase_rate_settings(position_only):
    start, tool, board = fixture()
    board.pop("visit_speeds")
    board.pop("visit_accelerations")
    board.update(point_distance_mm=0, path_mode="straight")
    steps = route(board, start, tool, position_only=position_only)
    phase = "position" if position_only else "probe_limit"
    assert [s["index"] for s in steps if s["phase"] == phase] == [0, 1]
    assert model.near(steps[-1]["positions"], start, [1e-8] * 4)


def test_straight_mode_does_not_require_the_optional_curve_driver_module(monkeypatch):
    import builtins

    original = builtins.__import__

    def legacy_import(name, globals=None, locals=None, fromlist=(), level=0):
        if name == "dobot_control" and "curved" in fromlist:
            raise ImportError("older installed driver has no native curves")
        return original(name, globals, locals, fromlist, level)

    start, tool, board = fixture()
    board["path_mode"] = "straight"
    monkeypatch.setattr(builtins, "__import__", legacy_import)
    steps = route(board, start, tool, position_only=True)
    assert len(steps) == 7
    assert not any("cp" in step or "via_positions" in step for step in steps)
    assert model.near(steps[-1]["positions"], start, [1e-8] * 4)


@pytest.mark.parametrize("field", ["cp", "speed", "acceleration", "positions", "via"])
def test_preview_rejects_changed_curve_payload(field):
    start, tool, board = fixture()
    steps = route(board, start, tool, position_only=True)
    state = dict(
        positions=start,
        instance_id="test",
        command_generation=1,
        feedback_generation=1,
        takeover_generation=0,
        frames=dict(revision=1),
        settings_revision=1,
    )

    class Client:
        def preview_curves(self, segments, *, start):
            moves = curved.plan(start, segments, wide.MODEL_WORKSPACE)
            result = dict(
                plan_id="one",
                identity=list(point.identity(state)),
                start=start,
                segments=copy.deepcopy(segments),
                interpolation="native_curve_v1",
                motion_authorized=False,
                planned_ratios=[
                    dict(speed_l=m.speed, acc_l=m.acceleration, cp=m.cp) for m in moves
                ],
            )
            row = next(s for s in result["segments"] if "via" in s)
            if field in ("positions", "via"):
                row[field][2] += 0.001
            else:
                row[field] += 1
            return result

    with pytest.raises(RuntimeError, match="冻结"):
        preview(Client(), state, steps, {"protocol": "native_curve_v1"})


def test_missing_capability_does_not_degrade_arcs_to_linear_segments():
    start, tool, board = fixture()
    steps = route(board, start, tool, position_only=True)
    with pytest.raises(ValueError, match="native_curve_v1"):
        preview(None, {}, steps, {"protocol": "positions_speed_v1"})


def test_encoder_noise_does_not_redefine_frozen_curve_yaw_or_geometry():
    start, tool, board = fixture()
    steps = route(board, start, tool, position_only=True)
    measured = start.copy()
    measured[3] += 1e-6
    state = dict(
        positions=measured,
        instance_id="test",
        command_generation=1,
        feedback_generation=1,
        takeover_generation=0,
        frames=dict(revision=1),
        settings_revision=1,
    )

    class Client:
        def preview_curves(self, segments, *, start):
            assert start == steps[0]["path_start_positions"]
            moves = curved.plan(start, segments, wide.MODEL_WORKSPACE)
            return dict(
                plan_id="one",
                identity=list(point.identity(state)),
                start=start,
                segments=segments,
                interpolation="native_curve_v1",
                motion_authorized=False,
                planned_ratios=[
                    dict(speed_l=m.speed, acc_l=m.acceleration, cp=m.cp) for m in moves
                ],
            )

    assert preview(Client(), state, steps, {"protocol": "native_curve_v1"})["start"] == start
    state["positions"][3] += 0.01
    with pytest.raises(RuntimeError, match="起点"):
        preview(Client(), state, steps, {"protocol": "native_curve_v1"})


def test_exact_feature_observations_cannot_be_replaced_by_nearby_blend_samples():
    start, tool, board = fixture()
    step = next(
        s for s in route(board, start, tool, position_only=True) if s["phase"] == "position"
    )
    sample = dict(positions=step["positions"].copy(), timestamp_ms=100, distance_m=0.002)
    sample["positions"][2] += 0.002
    with pytest.raises(RuntimeError, match="精确"):
        waypoint(sample, step, tool, 90)


def test_recipe_defaults_and_choice_survive_preview():
    old = copy.deepcopy(DEFAULTS)
    old.pop("path_mode")
    assert recipe(old)["path_mode"] == "straight"
    data = recipe(dict(DEFAULTS, path_mode="rounded"))
    backend = Rehearsal()
    try:
        result = backend.preview(data, None)
        public = result.public()
        assert public["path_mode"] == "rounded"
        assert len(public["path_m"]) > public["legs"]
        assert max(p[2] for p in public["path_m"]) == pytest.approx(result.plan["start_tcp_m"][2])
    finally:
        backend.temp.cleanup()
