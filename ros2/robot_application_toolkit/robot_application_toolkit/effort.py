"""Empirical actuator-effort classifier; output is not certified suction force."""

import math
import statistics


def _samples(values):
    if len(values) < 10 or any(type(x) not in (int, float) or not math.isfinite(x) for x in values):
        raise ValueError("at least ten finite effort samples are required for each condition")
    return [float(x) for x in values]


def calibrate_effort(empty, attached, margin):
    empty, attached = _samples(empty), _samples(attached)
    if not math.isfinite(margin) or margin <= 0:
        raise ValueError("margin must be positive in the actuator's reported effort units")
    # Keep the observed full ranges, rather than discarding inconvenient outliers.
    empty_range = [min(empty) - margin, max(empty) + margin]
    attached_range = [min(attached) - margin, max(attached) + margin]
    if max(empty_range[0], attached_range[0]) <= min(empty_range[1], attached_range[1]):
        raise ValueError("empty and attached effort ranges overlap; effort cannot distinguish them")
    return {
        "empty_range": empty_range,
        "attached_range": attached_range,
        "empty_median": statistics.median(empty),
        "attached_median": statistics.median(attached),
        "margin": margin,
    }


def classify_effort(samples, calibration):
    samples = _samples(samples)
    for label, key in (("attached", "attached_range"), ("empty", "empty_range")):
        low, high = calibration[key]
        if all(low <= value <= high for value in samples):
            return label
    return "uncertain"
