"""Reassess saved spring evidence without changing the original observations."""

import math


def review_config(config, verified_direction=None):
    """Apply an explicit later direction measurement without altering the raw plan."""
    result = dict(config)
    if verified_direction is not None:
        if type(verified_direction) is not int or verified_direction not in (-1, 1):
            raise ValueError("review requires an explicitly verified nonzero direction")
        result["verified_compression_direction"] = verified_direction
    return result


def qualify_contact(contact, config):
    reasons = []
    held, returned = contact.get("held", []), contact.get("returned", [])
    if not contact.get("visual_stop"):
        reasons.append("no visual stopping trigger")
    if len(held) < 3 or len(returned) < 3:
        reasons.append("incomplete held or returned observations")
    selected = held[-3:] + returned[-3:]
    sequences = [row.get("sequence") for row in selected]
    if len(set(sequences)) != len(sequences):
        reasons.append("observations do not have distinct camera sequences")
    direction = config.get("verified_compression_direction", config.get("compression_direction", 1))
    if direction not in (-1, 1):
        reasons.append("compression direction has not been verified")
    signs = set()
    for row in selected:
        spring = row.get("spring") or {}
        amount = spring.get("compression_px", float("nan"))
        delta = spring.get("relative_translation_px", [float("nan")] * 2)[1]
        if row.get("error") or not all(math.isfinite(v) for v in (amount, delta)):
            reasons.append("invalid spring observation")
            continue
        if row in held[-3:]:
            signs.add(1 if delta > 0 else -1 if delta < 0 else 0)
            if amount < config["trigger_px"]:
                reasons.append("held compression below full stopping threshold")
            if direction and delta * direction < config["trigger_px"]:
                reasons.append("held motion disagrees with configured compression direction")
        elif abs(amount) > 1.5:
            reasons.append("spring did not return to free reference")
    if len(signs) != 1 or 0 in signs:
        reasons.append("held compression direction is inconsistent")
    return {
        "qualified": not reasons,
        "reasons": sorted(set(reasons)),
        "criterion": "last three held frames above full trigger, consistent direction, free return",
        "trigger_px": config["trigger_px"],
        "compression_direction": direction,
        "scope": "spring contact evidence; not physical TCP acceptance",
    }
