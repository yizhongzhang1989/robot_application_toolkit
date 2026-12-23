"""Site policy for identity evidence from a partly occluded, fixed-view board.

This is image evidence only. Callers still own source/camera authentication,
frame freshness, robot interlocks and physical calibration acceptance.
No hardware client is imported and no motion entrance calls this policy implicitly.
"""

import hashlib
import json

import numpy as np

POLICY = "april36h11_partial_cells_v1"
CORNER_POLICY = "april36h11_corner_window_v3"
_PARAMETERS = {
    "minimum_other_corners": 24,
    "maximum_reprojection_rms_px": 1.0,
    "minimum_common_corners": 24,
    "maximum_median_displacement_px": 1.5,
    "maximum_corner_displacement_px": 2.0,
    "minimum_known_data_cells": 32,
    "minimum_candidate_margin_bits": 7,
    "maximum_damaged_cells": 8,
    "maximum_damage_extent_cells": 4,
}
_CORNER_ORIGINS = {
    "top_left": (0, 0),
    "top_right": (0, 6),
    "bottom_left": (6, 0),
    "bottom_right": (6, 6),
}


def _parameters(policy, occlusion_corner):
    if policy == POLICY and occlusion_corner is None:
        return dict(_PARAMETERS)
    if (
        policy != CORNER_POLICY
        or not isinstance(occlusion_corner, str)
        or occlusion_corner not in _CORNER_ORIGINS
    ):
        raise ValueError("identity policy requires its explicit supported corner selection")
    r, c = _CORNER_ORIGINS[occlusion_corner]
    return {
        **_PARAMETERS,
        "maximum_damaged_cells": 16,
        "require_connected_damage": False,
        "occlusion_corner": occlusion_corner,
        "damage_window_cells": [r, c, r + 4, c + 4],
    }


def _digest(value):
    return hashlib.sha256(
        json.dumps(value, sort_keys=True, allow_nan=False, separators=(",", ":")).encode()
    ).hexdigest()


def _camera_context(calibration, intrinsics, camera_id):
    config = calibration.pattern_config
    if (
        config["pattern_id"] != "grid_board"
        or config["parameters"]["dictionary_id"] != 20
        or config["parameters"]["border_bits"] != 2
    ):
        raise ValueError("this site policy requires AprilTag 36h11 with two border cells")
    if not isinstance(camera_id, str) or not camera_id.strip():
        raise ValueError("explicit camera identity required")
    return {
        "camera_id": camera_id,
        "pattern_sha256": calibration.pattern_sha256,
        "dictionary_bytes_sha256": hashlib.sha256(
            calibration.pattern.aruco_dict.bytesList.tobytes()
        ).hexdigest(),
        "intrinsics_sha256": _digest(intrinsics),
    }


def _context(calibration, image, intrinsics, camera_id):
    context = _camera_context(calibration, intrinsics, camera_id)
    image = np.asarray(image)
    if (
        image.dtype != np.uint8
        or image.ndim not in (2, 3)
        or not image.size
        or (image.ndim == 3 and image.shape[2] != 3)
        or list(image.shape[1::-1]) != intrinsics["image_size"]
    ):
        raise ValueError("original uint8 image must match fixed-camera intrinsics dimensions")
    return {
        **context,
        "image_shape": list(image.shape),
        "image_pixels_sha256": hashlib.sha256(image.tobytes()).hexdigest(),
    }


def _observe(calibration, image, intrinsics, marker_id, parameters):
    proposal = calibration.propose_marker_region(
        image,
        marker_id,
        intrinsics["camera_matrix"],
        intrinsics["distortion_coefficients"],
        minimum_corners=parameters["minimum_other_corners"],
        maximum_reprojection_rms_px=parameters["maximum_reprojection_rms_px"],
    )
    inspection = calibration.inspect_marker_region_codes(image, proposal["region_corners_px"])
    return proposal, inspection


def _matches(inspection, marker_id):
    candidate = inspection.get("unique_compatible_candidate")
    return (
        candidate is not None
        and candidate["id"] == marker_id
        and candidate["rotation_ccw_quarter_turns"] == 0
        and candidate["in_configured_board"]
    )


def make_marker_identity_reference(
    calibration, image, intrinsics, marker_id, *, camera_id, policy=POLICY, occlusion_corner=None
):
    """Freeze a full, zero-error code before allowing later partial comparisons.

    The caller selects the target from its task's existing frozen board geometry.
    This reference cannot be created from a merely compatible partial image.
    Pixel and intrinsics hashes describe these inputs, not camera authenticity.
    The optional corner policy freezes one 4x4 corner of the native 10x10 code
    grid. It never masks or erases reliable bits inside that geometric window.
    """
    parameters = _parameters(policy, occlusion_corner)
    context = _context(calibration, image, intrinsics, camera_id)
    proposal, inspection = _observe(calibration, image, intrinsics, marker_id, parameters)
    if not inspection["strict_decode"]["found"] or not _matches(inspection, marker_id):
        raise ValueError(
            "identity reference requires the complete selected code in native rotation"
        )
    evidence = {
        "policy": policy,
        "parameters": parameters,
        "marker_id": marker_id,
        "context": context,
        "proposal": proposal,
        "inspection": inspection,
    }
    return {"sha256": _digest(evidence), "evidence": evidence}


def _damage(inspection, parameters):
    cells = inspection["strict_decode"].get("cell_evidence")
    if cells is None:
        return {"compact": False, "cells": [], "extent": None}
    damaged = {tuple(p) for p in cells["uncertain_cells"] + cells["nonblack_border_cells"]}
    if not damaged:
        return {"compact": True, "cells": [], "extent": [0, 0], "within_declared_corner": True}
    pending = set(damaged)
    stack = [pending.pop()]
    while stack:
        r, c = stack.pop()
        neighbours = {(r - 1, c), (r + 1, c), (r, c - 1), (r, c + 1)} & pending
        pending -= neighbours
        stack.extend(neighbours)
    extent = [max(p[k] for p in damaged) - min(p[k] for p in damaged) + 1 for k in (0, 1)]
    window = parameters.get("damage_window_cells")
    return {
        "compact": (not pending or not parameters.get("require_connected_damage", True))
        and len(damaged) <= parameters["maximum_damaged_cells"]
        and max(extent) <= parameters["maximum_damage_extent_cells"],
        "observed_damage_connected": not pending,
        "cells": [list(p) for p in sorted(damaged)],
        "extent": extent,
        "within_declared_corner": window is None
        or all(window[0] <= r < window[2] and window[1] <= c < window[3] for r, c in damaged),
    }


def validate_marker_identity_reference(calibration, intrinsics, reference, *, camera_id, marker_id):
    """Check a task's frozen identity context before opening runtime clients."""
    context = _camera_context(calibration, intrinsics, camera_id)
    evidence = reference["evidence"]
    parameters = _parameters(evidence["policy"], evidence["parameters"].get("occlusion_corner"))
    shape = evidence["context"]["image_shape"]
    if (
        reference["sha256"] != _digest(evidence)
        or evidence["parameters"] != parameters
        or type(marker_id) is not int
        or evidence["marker_id"] != marker_id
        or any(context[k] != evidence["context"][k] for k in context)
        or len(shape) not in (2, 3)
        or (len(shape) == 3 and shape[2] != 3)
        or shape[:2][::-1] != intrinsics["image_size"]
        or not evidence["inspection"]["strict_decode"]["found"]
        or not _matches(evidence["inspection"], evidence["marker_id"])
    ):
        raise ValueError("frozen complete identity reference or camera context changed")


def assess_marker_identity(calibration, image, intrinsics, reference, *, camera_id):
    """Evaluate fixed-view code evidence under an explicit, bounded site policy.

    The dictionary's minimum distance is 11; with <=4 erased data cells, other
    codes remain >=7 bits away if all retained bits are correct. This conditional
    bound is not an image confidence probability or evidence of physical contact.
    Reference files must additionally be hash-bound by the consuming task plan.
    """
    context = _context(calibration, image, intrinsics, camera_id)
    evidence = reference["evidence"]
    validate_marker_identity_reference(
        calibration, intrinsics, reference, camera_id=camera_id, marker_id=evidence["marker_id"]
    )
    if context["image_shape"] != evidence["context"]["image_shape"]:
        raise ValueError("frozen complete identity reference or camera context changed")
    parameters = _parameters(evidence["policy"], evidence["parameters"].get("occlusion_corner"))
    result = {
        "policy": evidence["policy"],
        "parameters": dict(parameters),
        "status": "rejected",
        "marker_id": evidence["marker_id"],
        "context": context,
        "reference_sha256": reference["sha256"],
        "identity_evidence_accepted": False,
        "native_target_corners_observed": False,
        "frame_freshness_verified": False,
        "physical_marker_centering_verified": False,
        "motion_authorized": False,
        "scope": "fixed-view image evidence only; requires independent runtime and physical gates",
    }
    try:
        proposal, inspection = _observe(
            calibration, image, intrinsics, evidence["marker_id"], parameters
        )
    except ValueError as exc:
        result["rejection_reasons"] = [str(exc)]
        return result
    result.update(proposal=proposal, inspection=inspection)
    original = evidence["proposal"]["board_observation"]
    current = proposal["board_observation"]
    original_pixels = dict(zip(original["corner_indices"], original["image_points"]))
    target_ids = set(proposal["excluded_target_corner_indices"])
    shifts = [
        float(np.linalg.norm(np.asarray(p) - original_pixels[i]))
        for i, p in zip(current["corner_indices"], current["image_points"])
        if i in original_pixels and i not in target_ids
    ]
    stability = {
        "common_corners": len(shifts),
        "median_displacement_px": float(np.median(shifts)) if shifts else None,
        "maximum_displacement_px": max(shifts) if shifts else None,
    }
    damage = _damage(inspection, parameters)
    checks = {
        "fixed_board_stable": len(shifts) >= parameters["minimum_common_corners"]
        and np.median(shifts) <= parameters["maximum_median_displacement_px"]
        and max(shifts) <= parameters["maximum_corner_displacement_px"],
        "data_coverage": inspection.get("total_data_cells") == 36
        and inspection.get("known_data_cells", 0) >= parameters["minimum_known_data_cells"],
        "known_cell_contrast": inspection.get("known_cell_contrast_passed", False),
        "zero_mismatch": inspection.get("minimum_mismatch_count") == 0
        and inspection.get("zero_mismatch_candidate_count") == 1,
        "dictionary_separation": inspection.get("candidate_margin_bits", 0)
        >= parameters["minimum_candidate_margin_bits"],
        "frozen_identity_and_rotation": _matches(inspection, evidence["marker_id"]),
        "compact_damage": damage["compact"],
    }
    if evidence["policy"] == CORNER_POLICY:
        checks["declared_corner"] = damage.get("within_declared_corner", False)
    checks = {key: bool(value) for key, value in checks.items()}
    accepted = all(checks.values())
    result.update(
        identity_evidence_accepted=accepted,
        native_target_corners_observed=target_ids.issubset(current["corner_indices"]),
        checks=checks,
        board_stability=stability,
        damage=damage,
        rejection_reasons=[key for key, ok in checks.items() if not ok],
    )
    if accepted:
        result["status"] = (
            "strict_code_match" if inspection["strict_decode"]["found"] else "partial_code_match"
        )
    return result
