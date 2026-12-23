"""Fit an offline spring-contact TCP candidate; never install a controller frame."""

import argparse
import hashlib
import inspect
import json
from pathlib import Path

import numpy as np
from robot_application_toolkit.tool_geometry import pose_matrix

from robot_calibration import assess_spring_contact_tip, fit_spring_contact_tip


def solve(
    planes_path,
    camera_solution_path,
    fit_ids,
    validation_ids=(),
    *,
    contact_model="circular_lip",
    axis_plane_constraint_path=None,
):
    planes_path, camera_solution_path = map(Path, (planes_path, camera_solution_path))
    planes = json.loads(planes_path.read_text())
    camera = json.loads(camera_solution_path.read_text())
    camera_hash = hashlib.sha256(camera_solution_path.read_bytes()).hexdigest()
    if planes["solution_sha256"] != camera_hash:
        raise ValueError("contact planes and camera solution have different provenance")
    constraint = None
    if axis_plane_constraint_path is not None:
        constraint_path = Path(axis_plane_constraint_path)
        constraint_data = json.loads(constraint_path.read_text())
        if (
            constraint_data.get("schema_version") != 1
            or constraint_data.get("camera_solution_sha256") != camera_hash
        ):
            raise ValueError("image axis constraint and camera solution have different provenance")
        constraint = constraint_data.get("constraint")
        if not isinstance(constraint, dict):
            raise ValueError("image axis constraint must contain an explicit constraint object")
    if set(fit_ids) & set(validation_ids):
        raise ValueError("fitting and validation must use separate contact visits")
    if len(set(fit_ids)) != len(fit_ids) or len(set(validation_ids)) != len(validation_ids):
        raise ValueError("contact selection contains repeated visit identities")
    contacts = {}
    for visit in planes["contacts"]:
        identity = visit["run"] + ":" + visit["id"]
        if identity in contacts:
            raise ValueError("plane inputs repeat a contact visit")
        if not visit.get("qualification", {}).get("qualified"):
            raise ValueError("plane inputs lack independent held/return qualification")
        if visit["qualification"].get("compression_direction") not in (-1, 1):
            raise ValueError("plane inputs lack a verified compression direction")
        # Last held frames establish persistent deflection after the visual stop.
        # Descent frames remain in raw evidence but do not enter this static fit.
        tail = visit["held_tail_sequences"]
        if len(tail) != 3 or len(set(tail)) != 3:
            raise ValueError("three distinct final held frames required")
        held = sorted(
            (row for row in visit["planes"] if row["stage"] == "held" and row["sequence"] in tail),
            key=lambda row: row["sequence"],
        )
        if (
            len(held) != 3
            or {row["sequence"] for row in held} != set(tail)
            or any(
                not np.isfinite(row["reprojection_rms_px"])
                or not 0 <= row["reprojection_rms_px"] <= 2.0
                for row in held
            )
        ):
            continue
        contacts[identity] = {
            "id": identity,
            "planes": held,
            "tracking_geometry": visit.get("tracking_geometry"),
        }
    requested = [*fit_ids, *validation_ids]
    if set(requested) - contacts.keys():
        raise ValueError("selected visit lacks three stable held planes below 2 px RMS")
    tracking = [contacts[identity]["tracking_geometry"] for identity in requested]
    if not tracking or any(value is None for value in tracking):
        raise ValueError("contact tracking geometry provenance is required")
    if any(value != tracking[0] for value in tracking):
        raise ValueError("contact tracking conventions differ; do not mix pixel travel scales")
    mount = np.asarray(camera["hand_eye"]["cam2end_matrix"])
    axis = mount[:3, :3].T @ np.array([0.0, 0.0, 1.0])
    result = {
        "status": "candidate",
        "accepted": False,
        "controller_frame_installed": False,
        "frames": camera["frames"],
        "camera_solution_sha256": camera_hash,
        "planes_sha256": hashlib.sha256(planes_path.read_bytes()).hexdigest(),
        "fit_implementation_sha256": hashlib.sha256(
            Path(inspect.getsourcefile(fit_spring_contact_tip)).read_bytes()
        ).hexdigest(),
        "axis_assumption": "spring extends along current nominal TCP +Z; transformed by candidate hand-eye rotation",
        "fit_ids": list(fit_ids),
        "validation_ids": list(validation_ids),
        "tracking_geometry": tracking[0],
        "contact_model": contact_model,
        "scope": "compressed-plane geometry candidate; physical corner targeting and complete robot accuracy remain unverified",
    }
    if constraint is not None:
        result["axis_plane_constraint_sha256"] = hashlib.sha256(
            constraint_path.read_bytes()
        ).hexdigest()
    try:
        fitted = fit_spring_contact_tip(
            [contacts[identity] for identity in fit_ids],
            contact_axis_camera=axis.tolist(),
            contact_model=contact_model,
            axis_plane_constraint=constraint,
            minimum_visits=8,
            condition_limit=100,
            lip_radius_bounds_m=(0, 0.015),
            spring_travel_bounds_m_per_px=(0.00002, 0.002),
        )
    except ValueError as exc:
        result.update(status="rejected", reason=str(exc))
        return result
    result["spring_contact_model"] = fitted
    point = mount @ np.r_[fitted["tip_camera_m"], 1.0]
    result["free_tip_in_current_tcp_m"] = point[:3].tolist()
    result["candidate_tool_translation_m"] = (pose_matrix(camera["frames"]["tool"]) @ point)[
        :3
    ].tolist()
    if validation_ids:
        assessment = assess_spring_contact_tip(
            fitted, [contacts[identity] for identity in validation_ids]
        )
        assessment["four_independent_visits_present"] = len(validation_ids) >= 4
        assessment["all_plane_residuals_within_half_mm"] = (
            max(map(abs, assessment["signed_plane_residuals_m"])) <= 0.0005
        )
        result["validation"] = assessment
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--planes", required=True)
    parser.add_argument("--camera-solution", required=True)
    parser.add_argument("--fit", nargs="+", required=True, help="run:visit identities")
    parser.add_argument("--validate", nargs="*", default=[])
    parser.add_argument(
        "--contact-model", choices=("circular_lip", "point"), default="circular_lip"
    )
    parser.add_argument("--output", required=True)
    parser.add_argument(
        "--axis-plane-constraint",
        help="local image-axis constraint with uncertainty and matching camera-solution hash",
    )
    args = parser.parse_args()
    result = solve(
        args.planes,
        args.camera_solution,
        args.fit,
        args.validate,
        contact_model=args.contact_model,
        axis_plane_constraint_path=args.axis_plane_constraint,
    )
    with Path(args.output).open("x") as output:
        json.dump(result, output, indent=2)
    print(
        json.dumps(
            {key: result[key] for key in ("status", "accepted", "controller_frame_installed")}
        )
    )


if __name__ == "__main__":
    main()
