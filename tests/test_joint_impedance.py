import numpy as np
import pytest
from robot_application_toolkit.joint_impedance import JointImpedance


def profile(count=7):
    return JointImpedance(
        [f"joint{i}" for i in range(count)],
        [10.0] * count,
        [0.5] * count,
        stiffness_max=500.0,
        damping_max=100.0,
    )


@pytest.mark.parametrize("bad", [[1.0] * 6, [0.0] * 7, [-1.0] * 7, [501.0] * 7, [float("nan")] * 7])
def test_invalid_batch_keeps_entire_previous_profile_and_revision(bad):
    gains = profile()
    before = gains.state()
    with pytest.raises(ValueError):
        gains.configure({"impedance.damping": [1.0] * 7, "impedance.stiffness": bad})
    assert gains.state() == before


@pytest.mark.parametrize("count", [3, 6, 7])
def test_si_torque_and_revision_acknowledgment_are_separate(count):
    gains = profile(count)
    torque, revision = gains.torque(
        [0.1] * count,
        [0.2] * count,
        [0.3] * count,
        target_velocity=[0.4] * count,
        feedforward=[1.0] * count,
    )
    np.testing.assert_allclose(torque, [3.1] * count)
    assert revision == 0 and gains.state()["applied_revision"] is None
    gains.configure({"impedance.stiffness": [20.0] * count, "impedance.damping": [1.0] * count})
    gains.applied(revision)
    assert gains.state()["revision"] == 1 and gains.state()["applied_revision"] == 0
    gains.configure({"impedance.stiffness": [20.0] * count})
    assert gains.state()["revision"] == 1
    with pytest.raises(ValueError):
        gains.configure({"unsupported": [1.0] * count})
    with pytest.raises(ValueError):
        gains.torque([float("inf")] * count, [0.0] * count, [0.0] * count)
