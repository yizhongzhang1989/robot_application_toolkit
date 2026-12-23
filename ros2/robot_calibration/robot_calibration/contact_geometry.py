"""Plane/axis geometry and compliant-contact estimation, without device commands."""

import numpy as np
from industry_cv.geometry.rigid import rigid_transform


def _unit(value):
    vector = np.asarray(value, dtype=float)
    if (
        vector.shape != (3,)
        or not np.isfinite(vector).all()
        or not np.isclose(np.linalg.norm(vector), 1)
    ):
        raise ValueError("a finite unit direction is required")
    return vector


def plane_from_board_pose(board_to_camera):
    pose = rigid_transform(board_to_camera)
    normal = pose[:3, 2]
    offset = float(normal @ pose[:3, 3])
    if abs(offset) < 1e-10:
        raise ValueError("board plane passes through the camera origin")
    sign = -1 if offset > 0 else 1
    return {"normal_camera": (sign * normal).tolist(), "offset_m": sign * offset}


def contact_axis_target(board_to_camera, tip_camera_m, axis_camera, target_board_m):
    """Align an axis/plane intersection with a board point, preserving signed gap.

    Geometry only: a negative gap, shallow approach or model uncertainty must be
    handled by the caller. No contact or motion eligibility is inferred here.
    """
    pose = rigid_transform(board_to_camera)
    tip, target = np.asarray(tip_camera_m, dtype=float), np.asarray(target_board_m, dtype=float)
    axis = _unit(axis_camera)
    if (
        tip.shape != (3,)
        or target.shape != (3,)
        or not np.isfinite([tip, target]).all()
        or abs(target[2]) > 1e-9
    ):
        raise ValueError("finite tip and on-plane board target required")
    normal = pose[:3, 2]
    cosine = float(normal @ axis)
    if abs(cosine) < 1e-8:
        raise ValueError("contact axis is parallel to the board plane")
    distance = float(normal @ (pose[:3, 3] - tip) / cosine)
    intersection = tip + distance * axis
    wanted = pose[:3, :3] @ target + pose[:3, 3]
    correction = wanted - intersection
    oriented = plane_from_board_pose(pose)
    return {
        "intersection_camera_m": intersection.tolist(),
        "intersection_board_m": (pose[:3, :3].T @ (intersection - pose[:3, 3])).tolist(),
        "target_camera_m": wanted.tolist(),
        "translation_camera_m": correction.tolist(),
        "tangential_error_m": float(np.linalg.norm(correction)),
        "axial_gap_m": distance,
        "axis_normal_cosine": float(np.asarray(oriented["normal_camera"]) @ axis),
        "scope": "model axis/plane intersection; independent physical centering unverified",
    }


def _contact_system(contacts, axis, shape):
    if shape not in ("point", "circular_lip"):
        raise ValueError("contact_model must be point or circular_lip")
    identities = [row["id"] for row in contacts]
    if not identities or len(set(identities)) != len(identities):
        raise ValueError("distinct contact visit identities required")
    rows, offsets, weights, groups = [], [], [], []
    for i, visit in enumerate(contacts):
        planes = visit["planes"]
        if not planes:
            raise ValueError("each contact needs observed planes")
        for plane in planes:
            normal = _unit(plane["normal_camera"])
            distance, compression = float(plane["offset_m"]), float(plane["compression_px"])
            if not np.isfinite([distance, compression]).all() or distance >= 0 or compression < 0:
                raise ValueError("camera-facing planes and nonnegative finite compression required")
            dot = float(normal @ axis)
            row = list(normal)
            if shape == "circular_lip":
                row.append(-np.sqrt(max(0, 1 - dot * dot)))
            row.append(-compression * dot)
            rows.append(row)
            offsets.append(distance)
            weights.append(1 / len(planes))
            groups.append(i)
    return tuple(np.asarray(x) for x in (rows, offsets, weights, groups))


def fit_spring_contact_tip(
    contacts,
    *,
    contact_axis_camera,
    contact_model="point",
    minimum_visits=None,
    condition_limit=1e6,
    lip_radius_bounds_m=(0, float("inf")),
    spring_travel_bounds_m_per_px=(0, float("inf")),
    axis_plane_constraint=None,
):
    """Fit free tip, positive compression scale and optional circular contact radius.

    p(c) = p(0) - c*k*axis; a tilted circular lip adds radius*sin(tilt) to
    the centre's signed plane distance. Each visit has equal total weight.
    Condition is evaluated after column normalization, before any optional prior.
    Tool size and experiment acceptance bounds are caller parameters.
    """
    contacts = list(contacts)
    axis = _unit(contact_axis_camera)
    a, b, weight, groups = _contact_system(contacts, axis, contact_model)
    dimension = a.shape[1]
    minimum = dimension + 1 if minimum_visits is None else minimum_visits
    if type(minimum) is not int or minimum <= dimension or len(contacts) < minimum:
        raise ValueError("insufficient independent contact visits for this model")
    if not np.isfinite(condition_limit) or condition_limit <= 1:
        raise ValueError("condition_limit must be finite and greater than one")
    scales = np.sqrt(np.sum(weight[:, None] * a * a, axis=0) / len(contacts))
    if np.any(scales <= 1e-15):
        raise ValueError("contact normals and deflections do not constrain the model")
    weighted = a / scales * np.sqrt(weight[:, None])
    singular = np.linalg.svd(weighted, compute_uv=False)
    condition = float(singular[0] / max(singular[-1], 1e-15))
    if np.linalg.matrix_rank(weighted) < dimension or condition > condition_limit:
        raise ValueError("contact normals and deflections do not constrain the model")
    design, observed = weighted, b * np.sqrt(weight)
    prior = None
    if axis_plane_constraint is not None:
        prior = axis_plane_constraint
        normal = _unit(prior["normal_camera"])
        sigma, contact_sigma = float(prior["sigma_m"]), float(prior["contact_sigma_m"])
        if (
            abs(normal @ axis) > 1e-6
            or not np.isfinite([sigma, contact_sigma]).all()
            or min(sigma, contact_sigma) <= 0
        ):
            raise ValueError("axis plane must be perpendicular with positive uncertainty")
        ratio = contact_sigma / sigma
        if not 1e-6 <= ratio <= 1e6:
            raise ValueError("axis-plane uncertainty ratio is numerically unbounded")
        prior_row = np.r_[normal, np.zeros(dimension - 3)]
        design = np.vstack([design, prior_row / scales * ratio])
        observed = np.r_[observed, 0.0]
    parameters = np.linalg.lstsq(design, observed, rcond=None)[0] / scales
    radius = float(parameters[3]) if contact_model == "circular_lip" else 0.0
    travel = float(parameters[-1])
    for value, interval in [(radius, lip_radius_bounds_m), (travel, spring_travel_bounds_m_per_px)]:
        bounds = np.asarray(interval, dtype=float)
        if (
            bounds.shape != (2,)
            or np.isnan(bounds).any()
            or bounds[0] < 0
            or bounds[1] <= bounds[0]
        ):
            raise ValueError("ordered nonnegative model bounds required")
        if not bounds[0] <= value <= bounds[1]:
            raise ValueError("fitted contact parameter lies outside caller model bounds")
    if travel <= 0:
        raise ValueError("spring travel must be positive")
    residual = a @ parameters - b
    inverse_scale = np.diag(1 / scales)
    bread = inverse_scale @ np.linalg.inv(design.T @ design) @ inverse_scale
    scores = np.asarray(
        [
            a[groups == i].T @ (weight[groups == i] * residual[groups == i])
            for i in range(len(contacts))
        ]
    )
    covariance = bread @ (scores.T @ scores) @ bread * len(contacts) / (len(contacts) - 1)
    result = {
        "model": f"{contact_model}_with_observed_spring_travel",
        "contact_model": contact_model,
        "tip_camera_m": parameters[:3].tolist(),
        "lip_radius_m": radius,
        "lip_radius_fitted": contact_model == "circular_lip",
        "spring_travel_m_per_px": travel,
        "contact_axis_camera": axis.tolist(),
        "training_contact_ids": [v["id"] for v in contacts],
        "condition": condition,
        "condition_definition": "visit-weighted column-normalized design",
        "visit_count": len(contacts),
        "plane_count": len(b),
        "visit_weighted_plane_rms_m": float(np.sqrt(np.sum(weight * residual**2) / len(contacts))),
        "signed_plane_residuals_m": residual.tolist(),
        "cluster_parameter_covariance": covariance.tolist(),
        "parameter_order": ["tip_x_m", "tip_y_m", "tip_z_m"]
        + (["lip_radius_m"] if contact_model == "circular_lip" else [])
        + ["spring_travel_m_per_px"],
        "independent_contact_validation_passed": False,
        "scope": "conditional contact geometry; plane scale, tool axis and elastic deformation uncertainty excluded",
    }
    if prior is not None:
        sensitivity = bread @ prior_row * ratio**2
        prior_covariance = np.outer(sensitivity, sensitivity) * sigma**2
        result["axis_plane_constraint"] = {
            **prior,
            "signed_tip_distance_m": float(prior_row @ parameters),
            "independent_measurement_count": 1,
        }
        result["axis_plane_parameter_covariance"] = prior_covariance.tolist()
        result["combined_conditional_parameter_covariance"] = (
            covariance + prior_covariance
        ).tolist()
    return result


def assess_spring_contact_tip(solution, contacts):
    """Evaluate every supplied held-out plane; failed/missing visits remain caller records."""
    contacts = list(contacts)
    if set(solution["training_contact_ids"]) & {v["id"] for v in contacts}:
        raise ValueError("validation contacts must be separate from fitting visits")
    shape = solution["contact_model"]
    a, b, weight, groups = _contact_system(contacts, _unit(solution["contact_axis_camera"]), shape)
    if shape == "point" and solution["lip_radius_m"] != 0:
        raise ValueError("point contact model requires zero radius")
    parameters = list(solution["tip_camera_m"])
    if shape == "circular_lip":
        parameters.append(solution["lip_radius_m"])
    parameters.append(solution["spring_travel_m_per_px"])
    if not np.isfinite(parameters).all():
        raise ValueError("finite model parameters required")
    residual = a @ parameters - b
    return {
        "visit_weighted_plane_rms_m": float(np.sqrt(np.sum(weight * residual**2) / len(contacts))),
        "signed_plane_residuals_m": residual.tolist(),
        "contact_mean_plane_residuals_m": {
            v["id"]: float(residual[groups == i].mean()) for i, v in enumerate(contacts)
        },
        "scope": "held-out plane residual; not physical corner centering or robot absolute accuracy",
    }
