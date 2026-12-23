"""Extract camera-frame planes from verified spring-contact image records.

Compressed observations are explicitly not zero-compression TCP constraints.
No robot or camera is opened; original evidence is never modified.
"""

import argparse
import hashlib
import inspect
import json
from pathlib import Path

import cv2
import numpy as np
from industry_cv import estimate_board_pose, filter_board_observation

from robot_calibration import CameraCalibration, plane_from_board_pose

from .contact_evidence import qualify_contact, review_config


def image_mask(definition, image_size):
    source = np.asarray(definition["image_size"], dtype=float)
    target = np.asarray(image_size, dtype=int)
    if source.shape != (2,) or not np.isfinite(source).all() or np.any(source <= 0):
        raise ValueError("invalid mask reference image size")
    mask = np.full(tuple(target[::-1]), 255, np.uint8)
    for rectangle in definition["rectangles"]:
        r = np.asarray(rectangle, dtype=float)
        if (
            r.shape != (4,)
            or not np.isfinite(r).all()
            or np.any(r[:2] < 0)
            or np.any(r[2:] > source)
            or np.any(r[:2] >= r[2:])
        ):
            raise ValueError("invalid excluded image rectangle")
        x0, y0 = np.floor(r[:2] * target / source).astype(int)
        x1, y1 = np.ceil(r[2:] * target / source).astype(int)
        mask[y0:y1, x0:x1] = 0
    return mask


def extract(directories, solution_path, output, mask_path=None, verified_direction=None):
    solution_path = Path(solution_path)
    solution = json.loads(solution_path.read_text())
    intrinsics = solution["wrist_intrinsics"]
    result = {
        "solution_sha256": hashlib.sha256(solution_path.read_bytes()).hexdigest(),
        "pattern_sha256": solution["pattern_sha256"],
        "contacts": [],
        "excluded_contacts": [],
        "tcp_calibrated": False,
        "verified_direction_override": verified_direction,
        "scope": "planes at observed spring deflection; not free-tip contact-onset planes",
        "adapter_source_sha256": hashlib.sha256(
            Path(inspect.getsourcefile(estimate_board_pose)).read_bytes()
        ).hexdigest(),
    }
    mask = None
    if mask_path:
        mask_path = Path(mask_path)
        definition = json.loads(mask_path.read_text())
        mask = image_mask(definition, intrinsics["image_size"])
        result["exclusion_mask"] = {
            "definition": definition,
            "sha256": hashlib.sha256(mask_path.read_bytes()).hexdigest(),
        }
    for directory in directories:
        root = Path(directory)
        report = json.loads((root / "report.json").read_text())
        plan = report["plan"]
        criteria = review_config(plan["contact"], verified_direction)
        if plan["frames"] != solution["frames"]:
            raise ValueError("controller frame configuration differs from camera solution")
        toolkit = CameraCalibration(
            plan["toolkit_root"], json.loads(Path(plan["pattern_config"]).read_text())
        )
        result["detector_source_sha256"] = hashlib.sha256(
            Path(inspect.getsourcefile(type(toolkit.pattern))).read_bytes()
        ).hexdigest()
        if toolkit.pattern_sha256 != solution["pattern_sha256"]:
            raise ValueError("contact board configuration differs from camera solution")
        contacts = []
        for row in report.get("contacts", []):
            qualification = qualify_contact(row, criteria)
            if qualification["qualified"]:
                contacts.append(row)
            else:
                result["excluded_contacts"].append(
                    {"run": root.name, "id": row["id"], **qualification}
                )
        if not contacts:
            continue
        records = [
            json.loads(line)
            for line in (root / "contact" / "raw-frames.jsonl").read_text().splitlines()
        ]
        for contact in contacts:
            levels = contact.get("static_compression_levels", [])
            level_by_sequence = {
                row["sequence"]: level["id"] for level in levels for row in level["held"]
            }
            data = {
                "run": root.name,
                "id": contact["id"],
                "planes": [],
                "rejected": [],
                "qualification": qualify_contact(contact, criteria),
                "held_tail_sequences": [row["sequence"] for row in contact["held"][-3:]],
                "approach_mode": criteria.get("approach_mode", "base_z"),
                "approach_direction_base": contact.get("approach_direction_base"),
                "tracking_geometry": {
                    key: criteria[key] for key in ("image_size", "moving_roi", "fixed_roi")
                }
                | {
                    "resampling": criteria.get("preview_resampling", "linear"),
                    "fixed_verification_rois": criteria.get("fixed_verification_rois", []),
                },
                "static_compression_levels": [
                    {
                        "id": level["id"],
                        "additional_step_m": level["additional_step_m"],
                        "held_tail_sequences": [row["sequence"] for row in level["held"][-3:]],
                    }
                    for level in levels
                ],
            }
            for record in sorted(records, key=lambda row: row["sequence"]):
                if (
                    record["label"] not in (contact["id"] + ":descent", contact["id"] + ":held")
                    and record["sequence"] not in level_by_sequence
                ):
                    continue
                image = cv2.imread(str(root / record["image"]))
                if image is None or list(image.shape[1::-1]) != intrinsics["image_size"]:
                    raise ValueError("missing image or changed contact camera resolution")
                observation = toolkit.observe(image)
                if mask is not None:
                    observation = filter_board_observation(observation, mask)
                if observation["count"] < 12:
                    data["rejected"].append(
                        {
                            "sequence": record["sequence"],
                            "reason": "fewer than twelve verified corners",
                        }
                    )
                    continue
                pose = estimate_board_pose(
                    observation, intrinsics["camera_matrix"], intrinsics["distortion_coefficients"]
                )
                data["planes"].append(
                    {
                        "image": record["image"],
                        "sequence": record["sequence"],
                        "stage": "static_held"
                        if level_by_sequence.get(record["sequence"]) not in (None, "initial")
                        else record["label"].split(":")[-1],
                        "compression_level_id": level_by_sequence.get(record["sequence"]),
                        "received_at_unix": record["received_at_unix"],
                        "compression_px": record["spring"]["compression_px"],
                        "signed_spring_translation_px": record["spring"]["relative_translation_px"],
                        "corner_indices": observation["corner_indices"],
                        "excluded_corner_indices": observation.get("excluded_corner_indices", []),
                        "image_points": observation["image_points"],
                        "object_points_m": observation["object_points_m"],
                        **pose,
                        **plane_from_board_pose(pose["board_to_camera"]),
                        "zero_compression_onset_verified": False,
                    }
                )
            result["contacts"].append(data)
            print(
                root.name,
                contact["id"],
                "observed planes",
                len(data["planes"]),
                "rejected",
                len(data["rejected"]),
                flush=True,
            )
    with Path(output).open("x") as destination:
        json.dump(result, destination, indent=2)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--captures", nargs="+", required=True)
    parser.add_argument("--solution", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--mask", help="local image-space tool exclusion rectangles")
    parser.add_argument("--verified-direction", type=int, choices=(-1, 1))
    args = parser.parse_args()
    extract(args.captures, args.solution, args.output, args.mask, args.verified_direction)


if __name__ == "__main__":
    main()
