"""Offline consistency check for the bounded, yaw-only SCARA worksheet example."""

import argparse
import math
from pathlib import Path

import numpy as np
import yaml
from robot_application_toolkit.kinematic_calibration import UrdfChain
from scipy.spatial.transform import Rotation

SCALES = {
    "revolute": {"deg": math.pi / 180, "rad": 1.0},
    "prismatic": {"mm": 0.001, "m": 1.0},
}


def check(profile, urdf):
    identity, joints = profile["identity"], profile["joints"]
    chain = UrdfChain(urdf, base_link=identity["base_frame"], tip_link=identity["flange_frame"])
    names = [joint["name"] for joint in joints]
    indices = [joint["wire_index"] for joint in joints]
    if len(names) != len(chain.names) or set(names) != set(chain.names):
        raise ValueError("joint names must match the movable URDF chain exactly")
    if any(type(i) is not int for i in indices) or sorted(indices) != list(range(len(names))):
        raise ValueError("wire_index must be a permutation starting at zero")
    if not profile["model_checks"]:
        raise ValueError("at least one independent nominal pose is required")

    by_name = {j.get("name"): j for j in chain.joints}
    scale = {}
    for row in joints:
        name, kind, unit = row["name"], row["type"], row["wire_unit"]
        joint = by_name[name]
        if kind != joint.get("type") or unit not in SCALES.get(kind, {}):
            raise ValueError(f"{name}: inconsistent joint type or wire unit")
        if type(row["sign"]) is not int or row["sign"] not in (-1, 1):
            raise ValueError(f"{name}: sign must be +1 or -1")
        lo, hi = row["bounds_si"]
        limit = joint.find("limit")
        if limit is None or not float(limit.attrib["lower"]) <= lo < hi <= float(
            limit.attrib["upper"]
        ):
            raise ValueError(f"{name}: check SI bounds against the URDF")
        scale[name] = row["sign"] * SCALES[kind][unit]

    print("command order:", names, "URDF order:", chain.names)
    for index, sample in enumerate(profile["model_checks"], 1):
        wire = sample["wire"]
        if len(wire) != len(names):
            raise ValueError(f"sample {index}: wrong wire vector length")
        q = {}
        for row in joints:
            name = row["name"]
            value = wire[row["wire_index"]] * scale[name] + row["zero_si"]
            lo, hi = row["bounds_si"]
            if not lo <= value <= hi:
                raise ValueError(f"sample {index}: {name} outside SI bounds")
            q[name] = value
        transform = chain.forward([q[name] for name in chain.names])
        rotation = Rotation.from_euler("z", sample["flange_yaw_deg"], degrees=True)
        xyz = np.asarray(sample["flange_xyz_m"], dtype=float)
        # Numerical consistency of the nominal model only, not physical acceptance tolerances.
        if xyz.shape != (3,) or not np.allclose(transform[:3, 3], xyz, atol=1e-8, rtol=0):
            raise ValueError(f"sample {index}: flange position mismatch")
        if not np.allclose(transform[:3, :3], rotation.as_matrix(), atol=1e-8, rtol=0):
            raise ValueError(f"sample {index}: flange orientation mismatch")
        print(f"sample {index}: nominal FK OK, q_SI = {[q[name] for name in names]}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("urdf", type=Path, help="expanded local URDF, not xacro")
    parser.add_argument(
        "--profile", type=Path, default=Path(__file__).with_name("commissioning.yaml")
    )
    args = parser.parse_args()
    check(yaml.safe_load(args.profile.read_text(encoding="utf-8")), args.urdf)
