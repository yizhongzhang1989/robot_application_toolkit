import numpy as np
import pytest
from robot_calibration.teaching import measured_point, sample_path, select_path
from scipy.spatial.transform import Rotation


def point(index, position, angle=0):
    return dict(
        timestamp=float(index),
        positions=[angle],
        joint_names=["j1"],
        pose=dict(
            position=[position, 0, 0],
            orientation=Rotation.from_rotvec([angle, 0, 0]).as_quat().tolist(),
        ),
    )


def test_uniform_path_sampling_ignores_dwell_and_preserves_measured_points():
    raw = [
        point(i, float(x))
        for i, x in enumerate([0] * 30 + list(np.linspace(0, 0.35, 351)) + [0.35] * 30)
    ]
    selected = sample_path(raw, 36)
    np.testing.assert_allclose(
        [p["pose"]["position"][0] for p in selected], np.linspace(0, 0.35, 36)
    )
    assert sum(p["split"] == "fit" for p in selected) == 30
    assert sum(p["split"] == "validation" for p in selected) == 6
    for selected_point in selected:
        assert selected_point["pose"] == raw[selected_point["recorded_index"]]["pose"]


def test_rotation_only_teaching_is_sampled_and_repeated_loop_poses_are_rejected():
    raw = [point(i, 0, float(a)) for i, a in enumerate(np.linspace(0, 1, 101))]
    assert len(sample_path(raw, 36)) == 36
    raw += [point(101 + i, 0, float(a)) for i, a in enumerate(np.linspace(0.99, 0, 100))]
    with pytest.raises(ValueError, match="too similar"):
        sample_path(raw, 36)


def test_explicit_sampling_preserves_recorded_order_and_measurements():
    raw = [point(i, i / 100, i / 100) for i in range(20)]
    indices = [0, 3, 5, 6, 8, 11, 14, 17]
    selected = select_path(raw, indices)
    assert [p["recorded_index"] for p in selected] == indices
    assert selected[5]["split"] == "validation"
    for p, i in zip(selected, indices):
        assert p["pose"] == raw[i]["pose"] and p["positions"] == raw[i]["positions"]
        assert "recorded_index" not in raw[i]
    for invalid in [None, [], [0], [0, 20], [3, 1], [1, 1], [True, 2]]:
        with pytest.raises(ValueError, match="indices"):
            select_path(raw, invalid)


@pytest.mark.parametrize("count", [1, 301, 3.5, True])
def test_invalid_sample_count_rejected(count):
    with pytest.raises(ValueError):
        sample_path([point(i, i / 10) for i in range(10)], count)


def test_stationary_short_and_out_of_order_recordings_cannot_be_planned():
    with pytest.raises(ValueError, match="no pose change"):
        sample_path([point(i, 0) for i in range(10)], 5)
    with pytest.raises(ValueError, match="more distinct"):
        sample_path([point(1, 0), point(2, 1)], 3)
    with pytest.raises(ValueError, match="timestamps"):
        sample_path([point(1, 0), point(1, 1)], 2)


def test_recording_uses_measured_values_even_during_physical_teaching():
    state = dict(
        backend="hardware",
        connected=True,
        errors=[],
        feedback_age=0.01,
        frames={"revision": 0},
        timestamp=1.0,
        positions=[0.1],
        joint_names=["j1"],
        target_positions=[0.9],
        tcp_pose=point(1, 0.2)["pose"],
        mode="physical_teach",
    )
    measured = measured_point(state, mode="hardware", frames={"revision": 0})
    assert measured["positions"] == [0.1]
    with pytest.raises(ValueError, match="configuration"):
        measured_point(state, mode="hardware", frames={"revision": 1})
    state["feedback_age"] = 0.3
    with pytest.raises(ValueError, match="fresh"):
        measured_point(state, mode="hardware", frames={"revision": 0})
