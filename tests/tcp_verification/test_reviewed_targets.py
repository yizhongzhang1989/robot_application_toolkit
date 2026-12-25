"""Reobserving a board must never replan the operator's frozen path."""

import copy
from contextlib import nullcontext
from types import SimpleNamespace

import numpy as np
import pytest
from dobot_control import curved, model, point, wide
from robot_calibration_ros.tcp_verification.adapters.m1 import backend
from robot_calibration_ros.tcp_verification.adapters.m1.scara_probe import review
from robot_calibration_ros.tcp_verification.board import Board
from robot_calibration_ros.tcp_verification.recipe import DEFAULTS
from robot_runtime_common.tcp_catalog import digest


@pytest.fixture
def preflight(tmp_path, monkeypatch):
    board = Board.__new__(Board)
    board.mount = np.eye(4)
    board.objects = np.array([[0.29, 0.08, -0.03], [0.31, 0.08, -0.03], [0.29, 0.10, -0.03]])
    board.workflow = SimpleNamespace(pattern_sha256="synthetic")
    view = dict(
        reference=dict(
            xyz=board.objects.tolist(),
            board_to_base=np.eye(4).tolist(),
            pose=dict(board_to_camera=np.eye(4).tolist()),
        ),
        targets=[
            dict(index=i, point_m=p.tolist(), board_point_m=p.tolist())
            for i, p in enumerate(board.objects)
        ],
        pattern_sha256="synthetic",
        tilt_deg=0,
    )
    board.freeze = lambda frames: copy.deepcopy(view)
    state = dict(
        positions=[0.1, 0.6, 0.10, 0.2],
        instance_id="synthetic",
        command_generation=0,
        feedback_generation=0,
        takeover_generation=0,
        settings_revision=0,
        joint_names=model.NAMES,
        frames=dict(
            revision=0,
            model_sha256="synthetic",
            tool=dict(position=[0, 0, 0], orientation=[0, 0, 0, 1]),
        ),
    )
    limits = dict(protocol="native_curve_v1", max_speed_l=100, max_acc_l=100, acc_l_selectable=True)
    info = dict(
        kinematics="m1pro_scara",
        instance_id=state["instance_id"],
        capabilities=[
            "point_motion",
            "shared_commands",
            "tcp_linear",
            "linear_path",
            "native_curve_path",
        ],
        linear_path_limits=limits,
        native_curve_limits=limits,
    )
    wire = []

    def preview_curves(segments, *, start):
        wire.append(copy.deepcopy(segments))
        moves = curved.plan(start, segments, wide.MODEL_WORKSPACE)
        return dict(
            plan_id="read-only",
            identity=list(point.identity(state)),
            start=start,
            segments=segments,
            interpolation="native_curve_v1",
            motion_authorized=False,
            planned_ratios=[dict(speed_l=m.speed, acc_l=m.acceleration, cp=m.cp) for m in moves],
        )

    # No enable, lease or motion methods exist on this read-only fixture.
    client = SimpleNamespace(
        info=lambda: info, server_instance="synthetic", preview_curves=preview_curves
    )
    entry = dict(
        definition=dict(position=[0, 0, -0.11]),
        model_binding=dict(model_geometry_sha256="synthetic", joint_names=model.NAMES),
    )
    source = SimpleNamespace(
        station="lab",
        catalog=None,
        root=tmp_path,
        toolkit=None,
        defaults=DEFAULTS,
        bindings=lambda: {"robot": "/test"},
        watch_paths=lambda: [],
        calibration=lambda args: (dict(manifest={}), entry, []),
        overview=lambda: nullcontext(SimpleNamespace(config=SimpleNamespace(device="synthetic"))),
    )
    devices = {
        k: dict(
            topics=dict(
                state=dict(name="/test/state"),
                image=dict(name="/image"),
                health=dict(name="/health"),
            )
        )
        for k in ("robot", "camera", "monitor")
    }
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_DOMAIN_ID", "215")
    monkeypatch.setattr(backend, "Board", lambda *args, **kwargs: board)
    monkeypatch.setattr(backend, "ComponentLock", lambda *args: SimpleNamespace(close=lambda: None))
    monkeypatch.setattr(backend, "M1RosClient", lambda **kwargs: nullcontext(client))
    monkeypatch.setattr(
        backend, "PreflightFeedback", lambda *args: SimpleNamespace(idle=lambda: state)
    )
    monkeypatch.setattr(backend, "RosImageSource", lambda *args, **kwargs: nullcontext(None))
    monkeypatch.setattr(backend.field, "discovery", lambda *args: nullcontext(lambda: devices))
    monkeypatch.setattr(backend.field, "stationary", lambda reader: None)
    monkeypatch.setattr(backend.field, "binding", lambda devices: {})
    frame = SimpleNamespace(sequence=1, image=None)
    monkeypatch.setattr(backend.field, "sample", lambda *args: [frame])
    monkeypatch.setattr(
        backend.field, "save_image", lambda path, image: path.write_bytes(b"synthetic")
    )
    monkeypatch.setattr(backend.field, "plan_files", lambda *args: None)
    job = SimpleNamespace(sha=None, check=lambda: None)
    app = backend.M1Backend(source)
    data = copy.deepcopy(DEFAULTS)
    data["path_mode"] = "rounded"
    data["speeds"] = {k: 100 for k in data["speeds"]}
    data["accelerations"] = {k: 100 for k in data["accelerations"]}
    full = copy.deepcopy(view)
    view["targets"] = view["targets"][:2]
    with app.session(data, app.directory(), job) as (draft, *_):
        sealed = copy.deepcopy(draft.plan)
    view.update(full)
    return app, job, data, sealed, view, board, wire


def test_extra_detections_preserve_frozen_route_and_controller_rates(preflight):
    app, job, data, sealed, view, board, wire = preflight
    sha = digest(sealed)
    with app.session(data, app.directory(), job, reviewed=sealed) as (draft, *_):
        review(sealed, sha, draft.plan, board)
        assert len(draft.plan["board"]["targets"]) == 3
        assert len(sealed["board"]["targets"]) == 2
        assert draft.plan["steps"] == sealed["steps"]
        assert draft.plan["reviewed_plan_sha256"] == sha
        assert draft.plan["planned_ratios"] == sealed["planned_ratios"]
    assert wire[0] == wire[1]
    assert digest(sealed) == sha


@pytest.mark.parametrize("fault", ["missing", "moved", "geometry", "duplicate"])
def test_rejected_observations_never_reach_controller_preflight(preflight, fault):
    app, job, data, sealed, view, board, wire = preflight
    if fault == "missing":
        view["targets"] = view["targets"][1:]
    elif fault == "duplicate":
        view["targets"].append(copy.deepcopy(view["targets"][0]))
    elif fault == "geometry":
        view["targets"][0]["point_m"][0] += 0.001
    else:
        # A self-consistent new pose beyond the existing 0.5 mm stability bound.
        view["reference"]["board_to_base"][0][3] += 0.001
        view["reference"]["pose"]["board_to_camera"][0][3] += 0.001
        for p in view["reference"]["xyz"]:
            p[0] += 0.001
        for target in view["targets"]:
            target["point_m"][0] += 0.001
    expected = dict(
        missing="缺失", moved="Board moved", geometry="frozen geometry", duplicate="repeated"
    )
    with pytest.raises(ValueError, match=expected[fault]):
        with app.session(data, app.directory(), job, reviewed=sealed):
            pytest.fail("invalid observation reached a usable session")
    assert len(wire) == 1


@pytest.mark.parametrize("key", ["speed_l", "acc_l", "cp"])
def test_extra_detections_do_not_allow_changed_reviewed_ratios(preflight, key):
    app, job, data, sealed, view, board, wire = preflight
    sealed["planned_ratios"][-1][key] = 99
    with app.session(data, app.directory(), job, reviewed=sealed) as (draft, *_):
        assert draft.plan["blockers"]
        with pytest.raises(ValueError):
            review(sealed, digest(sealed), draft.plan, board)
