"""Offline, joint-count independent precision screening. No ROS or device access."""

import numpy as np
from scipy.optimize import lsq_linear


def _matrix(value, shape=None):
    a = np.asarray(value)
    if (
        a.dtype.kind not in "fiu"
        or a.ndim != 2
        or not np.isfinite(a).all()
        or (shape is not None and a.shape != shape)
    ):
        raise ValueError("Expected matching finite sample-by-joint matrices")
    return a.astype(float)


def _rms(x):
    return np.sqrt(np.mean(x * x, axis=0))


def fit_residual(train, validation, *, friction_speed=0.04, bounds=(0.002, 0.0006, 0.0003)):
    """Predict delayed position error from reference motion and gravity demand.

    Compare a fixed model to a nested model with one extra interaction per
    feature. Fit all normalization and coefficients on the training run only.
    The result is a hypothesis about residuals, not closed-loop performance.
    """
    if not np.isfinite(friction_speed) or friction_speed <= 0:
        raise ValueError("Positive friction speed required")
    if (
        not train.get("run_id")
        or not validation.get("run_id")
        or train["run_id"] == validation["run_id"]
    ):
        raise ValueError("Use separate training and validation runs")
    limits = np.array(bounds, dtype=float)
    if limits.shape != (3,) or not np.isfinite(limits).all() or min(limits) <= 0:
        raise ValueError("Expected three positive coefficient limits")

    def inputs(data):
        e = _matrix(data["error"])
        if len(e) < 100 or not e.shape[1]:
            raise ValueError("Insufficient motion observations")
        v, a, g = (_matrix(data[k], e.shape) for k in ("velocity", "acceleration", "gravity"))
        return e, np.stack([v, np.tanh(v / friction_speed), a], axis=2), np.abs(g)

    y, x, load = inputs(train)
    test, z, test_load = inputs(validation)
    if test.shape[1] != y.shape[1]:
        raise ValueError("Inconsistent axes")
    center = np.median(load, axis=0)
    span = np.percentile(abs(load - center), 95, axis=0)
    active = span >= 0.01

    def expanded(features, demand):
        level = np.clip((demand - center) / np.maximum(span, 0.01), -1.0, 1.0) * active
        return np.concatenate([features, features * level[:, :, None]], axis=2)

    def fit(features, held_out, cap):
        coefficients = []
        for j in range(y.shape[1]):
            a = features[:, j, :]
            # Small regularizer in normalized coefficient units. Zero excitation
            # cannot manufacture an arbitrary phase/friction adjustment.
            lhs = np.vstack([a * cap, np.eye(len(cap)) * 0.001])
            rhs = np.r_[y[:, j], np.zeros(len(cap))]
            solution = lsq_linear(lhs, rhs, bounds=(-1.0, 1.0), method="bvls")
            if not solution.success:
                raise ValueError("Bounded residual fit failed")
            coefficients.append(solution.x * cap)
        prediction = np.einsum("ijk,jk->ij", held_out, coefficients)
        return dict(
            coefficients=np.asarray(coefficients).tolist(),
            validation_rms_rad=_rms(test - prediction).tolist(),
            peak_correction_rad=np.max(abs(prediction), axis=0).tolist(),
        )

    return dict(
        samples=[len(y), len(test)],
        validation_before_rad=_rms(test).tolist(),
        load_center_nm=center.tolist(),
        load_span_nm=span.tolist(),
        load_observable=active.tolist(),
        fixed=fit(x, z, limits),
        scheduled=fit(expanded(x, load), expanded(z, test_load), np.r_[limits, limits / 2]),
        hardware_verified=False,
        deployed=False,
    )


def impedance_shadow(gravity, dt, kp, kd, ceilings, center, span, *, fraction=0.02):
    """Replay a load schedule without a command path. Gravity is a load proxy.

    Normalize only against frozen training statistics; keep damping ratio
    approximately constant. Return to the baseline on unobservable axes.
    """
    load = _matrix(gravity)
    n, axes = load.shape
    dt = np.asarray(dt, dtype=float)
    if dt.shape != (n,) or not np.all((dt > 0) & (dt <= 0.02)):
        raise ValueError("Invalid feedback interval")
    arrays = [np.asarray(x, dtype=float) for x in (kp, kd, ceilings, center, span)]
    if any(a.shape != (axes,) or not np.isfinite(a).all() for a in arrays):
        raise ValueError("Expected per-axis commissioning data")
    kp, kd, ceilings, center, span = arrays
    if (
        not 0 <= fraction <= 0.02
        or min(kp) <= 0
        or min(kd) <= 0
        or min(span) < 0
        or min(center) < 0
        or np.any(kp > ceilings)
    ):
        raise ValueError("Invalid impedance envelope")
    u = np.clip((abs(load) - center) / np.maximum(span, 0.01), -1.0, 1.0) * (span >= 0.01)
    desired = np.minimum(1 + fraction * u, ceilings / kp)
    gain = np.ones(axes)
    history = np.empty_like(load)
    for i, step in enumerate(dt):
        # At most 1 percent of nominal stiffness per second. Never catch up
        # using an unobserved interval after a dropout.
        gain += np.clip(desired[i] - gain, -0.01 * step, 0.01 * step)
        history[i] = gain
    return history * kp, np.sqrt(history) * kd
