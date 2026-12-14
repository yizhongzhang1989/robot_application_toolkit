"""A new robot can screen residuals before any hardware gain change."""

import numpy as np
import pytest
from robot_application_toolkit.tracking_identification import fit_residual, impedance_shadow


def test_unseen_load_interaction_and_unobservable_axes():
    def dataset(seed):
        rng = np.random.default_rng(seed)
        v, a, g = rng.normal(size=(3, 2000, 4))
        g[:, 0] = 0.0
        # A known load-dependent lead should survive a new, independent run.
        error = (0.0007 + 0.0006 * np.clip((abs(g) - 0.66) / 1.3, -1.0, 1.0)) * v
        return dict(run_id=str(seed), error=error, velocity=v, acceleration=a, gravity=g)

    train = dataset(17)
    result = fit_residual(train, dataset(75))
    assert result["load_observable"] == [False, True, True, True]
    assert max(result["scheduled"]["validation_rms_rad"][1:]) < 0.0001
    assert min(result["fixed"]["validation_rms_rad"][1:]) > 0.00015
    assert not result["hardware_verified"]
    with pytest.raises(ValueError):
        fit_residual(train, train)


def test_impedance_shadow_limits_rates_saturation_and_dropouts():
    args = ([20.0, 100.0, 50.0], [1.0, 3.0, 2.0], [100.0] * 3, [1.0, 1.0, 0.0], [1.0, 1.0, 0.0])
    load = np.tile([2.0, 2.0, 5.0], (600, 1))
    dt = np.full(len(load), 0.005)
    k, b = impedance_shadow(load, dt, *args)
    assert k[-1] == pytest.approx([20.4, 100.0, 50.0])
    assert np.max(abs(np.diff(k[:, 0]))) <= 0.001000001
    np.testing.assert_allclose((b / args[1]) ** 2, k / args[0])
    dt[55] = 0.1
    with pytest.raises(ValueError):
        impedance_shadow(load, dt, *args)
