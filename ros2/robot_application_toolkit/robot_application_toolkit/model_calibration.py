"""Explicit, instance-bound model installation; no robot IO or actuator zero changes."""

import copy
import hashlib
import json
from pathlib import Path

from .kinematic_calibration import UrdfChain


def corrected_description(nominal, descriptor):
    """Rebuild the same portable URDF for runtime FK, ROS TF and web viewers."""
    chain = UrdfChain(nominal, base_link=descriptor["base_link"], tip_link=descriptor["tip_link"])
    if descriptor.get("schema_version") != 1 or (
        descriptor["nominal_urdf_sha256"] != chain.sha256
        or descriptor["joint_names"] != chain.names
    ):
        raise ValueError("calibration nominal model or joint identity mismatch")
    parameters, corrections = descriptor["parameters"], descriptor["corrections"]
    allowed = chain.parameters(geometry=True)
    if (
        not parameters
        or any(p not in allowed for p in parameters)
        or len({p["name"] for p in parameters}) != len(parameters)
    ):
        raise ValueError("calibration contains unsupported or repeated model parameters")
    raw = chain.description(parameters, corrections)
    expected = descriptor.get("model_sha256")
    if expected and hashlib.sha256(raw).hexdigest() != expected:
        raise ValueError("corrected model checksum mismatch")
    return raw


def load_instance_calibration(nominal, file, *, instance_id):
    """Load a frozen identification plus disjoint validation for one declared robot."""
    raw = Path(file).read_bytes()
    bundle = json.loads(raw)
    if (
        bundle.get("schema_version") != 1
        or not isinstance(instance_id, str)
        or not instance_id
        or bundle.get("robot_instance_id") != instance_id
    ):
        raise ValueError("calibration robot instance identity mismatch")
    report, validation = bundle["identification"], bundle["independent_validation"]
    digest = hashlib.sha256(
        json.dumps(report, sort_keys=True, allow_nan=False).encode()
    ).hexdigest()
    if (
        validation.get("identification_sha256") != digest
        or validation.get("refitted") is not False
        or validation.get("accepted") is not True
        or report.get("validation_improved") is not True
        or report.get("optimizer_success") is not True
        or report.get("at_bounds")
    ):
        raise ValueError("calibration requires successful frozen independent validation")
    for key in ("view_ids", "source_hashes"):
        source, new = report.get("provenance", {}).get(key, []), validation.get(key, [])
        if not source or len(new) < 6 or len(set(new)) != len(new) or set(source) & set(new):
            raise ValueError("independent validation must use disjoint images")
    descriptor = {
        key: copy.deepcopy(report[key])
        for key in (
            "schema_version",
            "nominal_urdf_sha256",
            "joint_names",
            "base_link",
            "tip_link",
            "parameters",
            "corrections",
        )
    }
    descriptor.update(
        robot_instance_id=instance_id,
        calibration_sha256=hashlib.sha256(raw).hexdigest(),
        validation_scope="frozen model on independent optical board observations",
        physical_accuracy_verified=False,
    )
    description = corrected_description(nominal, descriptor)
    descriptor["model_sha256"] = hashlib.sha256(description).hexdigest()
    return descriptor, description
