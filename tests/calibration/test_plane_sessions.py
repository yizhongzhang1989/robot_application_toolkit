"""Planar sessions use synthetic correspondences, never hardware success claims."""

import copy
import time

import numpy as np
import pytest
from robot_calibration.plane_calibration import PlaneSessions


def feedback(x=0.1, y=0.2, z=0.03):
    return dict(
        frames=dict(
            tool=dict(position=[0, 0, 0.1], orientation=[0, 0, 0, 1]),
            reference=dict(position=[0, 0, 0], orientation=[0, 0, 0, 1]),
            revision=1,
        ),
        tcp_pose=dict(position=[x, y, z], orientation=[0, 0, 0, 1]),
        timestamp=time.time(),
        joint_names=["r1", "r2", "z", "r4"],
        positions=[0, 0, 0.03, 0],
    )


@pytest.fixture
def plane(tmp_path):
    store = PlaneSessions(tmp_path, "sim")
    state = feedback()
    value = store.create(
        camera_id="top",
        robot_id="scara",
        frame_id="base",
        setup_id="fixture",
        frames=state["frames"],
        pose=state["tcp_pose"],
        image_size=[640, 480],
        binding={},
    )
    return store, value


def add(store, value, pixel, role="fit", **changes):
    u, v = pixel
    before = feedback(0.1 + u * 0.0002, 0.2 + v * 0.0002)
    args = dict(
        image=np.zeros((480, 640, 3), np.uint8),
        pixel=pixel,
        before=before,
        after=copy.deepcopy(before),
        binding={},
        role=role,
        snapshot_id=str(time.time_ns()),
    )
    args.update(changes)
    return store.append(value["id"], **args)


def fit(store, value):
    for pixel in [(80, 60), (560, 60), (560, 420), (80, 420)]:
        add(store, value, pixel)
    return store.solve(value["id"])


def test_full_flow_units_versions_and_independent_validation(plane):
    store, value = plane
    result = fit(store, value)
    assert result["fit_max_error_m"] < 1e-6
    with pytest.raises(ValueError, match="验证启用"):
        store.project(value["id"], [320, 240])
    point = store.project(value["id"], [320, 240], preview=True)
    np.testing.assert_allclose(point["position_m"], [0.164, 0.248, 0.03], atol=1e-7)
    assert point["robot_id"] == "scara" and point["acquisition_mode"] == "sim"
    assert not point["motion_authorized"] and not point["active"]
    with pytest.raises(ValueError, match="新位置验证"):
        store.activate(value["id"])
    validation = add(store, value, [320, 240], "validation")
    report = store.validate(value["id"])
    assert report["passed"] and report["max_error_m"] < 1e-6
    assert report["sample_ids"] == [validation["id"]]
    store.activate(value["id"])
    assert store.project(value["id"], [320, 240])["active"]
    reopened = PlaneSessions(store.root.parent, "sim")
    assert reopened.project(value["id"], [320, 240])["solution_id"] == result["id"]
    with pytest.raises(ValueError, match="outside"):
        store.project(value["id"], [5, 5])
    add(store, value, [200, 200], "validation")
    with pytest.raises(ValueError, match="新位置验证"):
        store.activate(value["id"])
    assert store.validate(value["id"])["passed"]
    store.activate(value["id"])
    add(store, value, [150, 150])
    assert store.solution(value["id"]) is None
    assert store.read(value["id"])["active_solution"] is None
    new = store.solve(value["id"])
    assert new["id"] != result["id"]
    with pytest.raises(ValueError, match="Validation requires"):
        store.validate(value["id"])


def test_bad_geometry_reused_validation_and_bad_fit_are_not_accepted(plane):
    store, value = plane
    fit(store, value)
    add(store, value, [80, 60], "validation")
    report = store.validate(value["id"])
    assert not report["passed"] and "validation_reuses_fit_locations" in report["failure_reasons"]
    with pytest.raises(ValueError, match="新位置验证"):
        store.activate(value["id"])
    sample = add(store, value, [320, 240], before=feedback(0.5, 0.5), after=feedback(0.5, 0.5))
    with pytest.raises(ValueError, match="residual"):
        store.solve(value["id"])
    store.exclude(value["id"], sample["id"])
    assert store.solve(value["id"])["fit_max_error_m"] < 1e-6
    assert (store.directory(value["id"]) / sample["image"]).exists()


@pytest.mark.parametrize(
    "change", ["height", "orientation", "frames", "resolution", "binding", "motion"]
)
def test_incompatible_correspondence_is_rejected(plane, change):
    store, value = plane
    before, after = feedback(), feedback()
    args = dict(before=before, after=after)
    if change == "height":
        before["tcp_pose"]["position"][2] = after["tcp_pose"]["position"][2] = 0.05
    if change == "orientation":
        before["tcp_pose"]["orientation"] = after["tcp_pose"]["orientation"] = [0, 0, 1, 0]
    if change == "frames":
        after["frames"]["revision"] = 2
    if change == "resolution":
        args["image"] = np.zeros((240, 320, 3), np.uint8)
    if change == "binding":
        args["binding"] = {"changed": True}
    if change == "motion":
        after["tcp_pose"]["position"][0] += 0.002
    with pytest.raises(ValueError):
        add(store, value, [100, 100], **args)
    assert not store.read(value["id"])["samples"]


def test_tampering_duplicate_snapshot_and_lens_configuration(plane):
    store, value = plane
    sample = add(store, value, [80, 60], snapshot_id="frozen")
    with pytest.raises(ValueError, match="已记录"):
        add(store, value, [90, 70], snapshot_id="frozen")
    (store.directory(value["id"]) / sample["image"]).write_bytes(b"changed")
    with pytest.raises(ValueError, match="原图已改变"):
        store.solve(value["id"])
    state = feedback()
    with pytest.raises(ValueError, match="provided together"):
        store.create(
            camera_id="top",
            robot_id="scara",
            frame_id="base",
            setup_id="fixture",
            frames=state["frames"],
            pose=state["tcp_pose"],
            image_size=[640, 480],
            binding={},
            lens={"camera_matrix": np.eye(3).tolist()},
        )


def test_workflow_profile_retains_errors_and_does_not_relax_frozen_motion(plane):
    store, standard = plane
    state = feedback()
    value = store.create(
        camera_id="top",
        robot_id="scara",
        frame_id="base",
        setup_id="workflow",
        frames=state["frames"],
        pose=state["tcp_pose"],
        image_size=[640, 480],
        binding={},
        validation_profile="workflow",
    )
    assert standard["height_tolerance_m"] == standard["max_error_m"] == 0.001
    assert value["height_tolerance_m"] == 0.005 and value["max_error_m"] == 0.010
    for u, v in [(80, 60), (560, 60), (560, 420), (80, 420)]:
        measured = feedback(0.1 + u * 0.0002, 0.2 + v * 0.0002, 0.033)
        measured["tcp_pose"]["orientation"] = [0, 0, np.sin(0.01), np.cos(0.01)]
        add(store, value, [u, v], before=measured, after=copy.deepcopy(measured))
    result = store.solve(value["id"])
    assert result["validation_profile"] == "workflow"
    measured = feedback(0.169, 0.248, 0.033)  # Real 5 mm XY residual is retained.
    add(store, value, [320, 240], "validation", before=measured, after=copy.deepcopy(measured))
    report = store.validate(value["id"])
    assert report["passed"] and report["max_error_m"] == pytest.approx(0.005, abs=1e-7)
    assert store.activate(value["id"])["validation_profile"] == "workflow"
    reopened = PlaneSessions(store.root.parent, "sim")
    assert reopened.project(value["id"], [320, 240])["validation_profile"] == "workflow"
    assert "no precision" in reopened.project(value["id"], [320, 240])["scope"]
    moving = copy.deepcopy(measured)
    moving["tcp_pose"]["position"][0] += 0.002
    with pytest.raises(ValueError, match="静止"):
        add(store, value, [330, 250], "validation", before=measured, after=moving)
    with pytest.raises(ValueError, match="高度"):
        add(store, value, [300, 200], before=feedback(z=0.036), after=feedback(z=0.036))


@pytest.mark.parametrize("external", [False, True])
def test_fixed_reference_alignment_repetitions_and_holdout_identity(plane, external):
    store, _ = plane
    state = feedback(z=0.15)  # Tool is lifted out of the reference image.
    value = store.create(
        camera_id="top",
        robot_id="scara",
        frame_id="base",
        setup_id="fixed",
        frames=state["frames"],
        pose=state["tcp_pose"],
        image_size=[640, 480],
        binding={},
        correspondence_mode="fixed_points",
    )
    pixels = [[80, 60], [560, 60], [560, 420], [80, 420], [320, 240], [360, 280]]
    anchors = [dict(id=f"point_{i}", pixel=p) for i, p in enumerate(pixels)]
    reference = store.set_reference(
        value["id"],
        image=np.zeros((480, 640, 3), np.uint8),
        anchors=anchors,
        source={"sequence": 1},
        fixed_confirmed=True,
    )
    assert not value["pose_initialized"]
    with pytest.raises(ValueError, match="确认 TCP"):
        add(store, value, pixels[0], anchor_id="point_0")
    for i in range(4):
        add(
            store,
            value,
            pixels[i],
            anchor_id=f"point_{i}",
            alignment_confirmed=True,
            reference_unchanged_confirmed=True,
        )
    assert store.read(value["id"])["plane_z_m"] == 0.03
    repeated = feedback(0.1164, 0.212)
    add(
        store,
        value,
        pixels[0],
        before=repeated,
        after=copy.deepcopy(repeated),
        anchor_id="point_0",
        alignment_confirmed=True,
        reference_unchanged_confirmed=True,
    )
    result = store.solve(value["id"])
    assert result["unique_fit_points"] == 4 and len(result["fit_ids"]) == 5
    assert result["repetitions"][0]["max_deviation_m"] == pytest.approx(0.0002)
    with pytest.raises(ValueError, match="未参与拟合"):
        add(
            store,
            value,
            pixels[0],
            "validation",
            anchor_id="point_0",
            alignment_confirmed=True,
            reference_unchanged_confirmed=True,
        )
    with pytest.raises(ValueError, match="底图"):
        add(
            store,
            value,
            [320, 241],
            "validation",
            anchor_id="point_4",
            alignment_confirmed=True,
            reference_unchanged_confirmed=True,
        )
    provenance = (
        dict(
            alignment_source="external_visual_confirmation",
            alignment_evidence=dict(
                method="Independent fixed-camera lip observations",
                artifact_sha256="a" * 64,
                observer_camera_ids=["side_a", "side_b"],
            ),
        )
        if external
        else {}
    )
    if external:
        for invalid in (
            {},
            {**provenance["alignment_evidence"], "observer_camera_ids": ["side_a", "side_a"]},
        ):
            with pytest.raises(ValueError, match="外部视觉确认"):
                add(
                    store,
                    value,
                    pixels[4],
                    "validation",
                    anchor_id="point_4",
                    alignment_confirmed=True,
                    reference_unchanged_confirmed=True,
                    alignment_source="external_visual_confirmation",
                    alignment_evidence=invalid,
                )
        assert len(store.read(value["id"])["samples"]) == 5
    sample = add(
        store,
        value,
        pixels[4],
        "validation",
        anchor_id="point_4",
        alignment_confirmed=True,
        reference_unchanged_confirmed=True,
        reference_check={"status": "operator_confirmation_required"},
        **provenance,
    )
    assert sample["reference_id"] == reference["id"] and sample[
        "alignment_source"
    ] == provenance.get("alignment_source", "operator_confirmed")
    if external:
        assert sample["alignment_evidence"]["artifact_sha256"] == "a" * 64
        assert sample["alignment_evidence"]["verified_by_node"] is False
    assert store.validate(value["id"])["passed"]
    store.activate(value["id"])
    assert PlaneSessions(store.root.parent, "sim").project(value["id"], pixels[4])["active"]
    with pytest.raises(ValueError, match="不能替换底图"):
        store.set_reference(
            value["id"],
            image=np.zeros((480, 640, 3), np.uint8),
            anchors=anchors,
            source={},
            fixed_confirmed=True,
        )
    (store.directory(value["id"]) / reference["image"]).write_bytes(b"tampered")
    with pytest.raises(ValueError, match="原图已改变"):
        store.validate(value["id"])
