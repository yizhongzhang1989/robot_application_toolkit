"""Offline serial-chain identification from measured joints and optical board poses.

No device connections or implicit deployment. Corrections belong to one physical
robot, and observable parameters are separated from camera/base gauge freedoms.
"""

import copy
import hashlib
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy.linalg import qr
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


def transform(vector):
    value = np.asarray(vector, dtype=float)
    if value.shape != (6,) or not np.isfinite(value).all():
        raise ValueError("finite translation and rotation vector required")
    matrix = np.eye(4)
    matrix[:3, 3] = value[:3]
    matrix[:3, :3] = Rotation.from_rotvec(value[3:]).as_matrix()
    return matrix


def rigid(matrix):
    value = np.asarray(matrix, dtype=float)
    if (
        value.shape[-2:] != (4, 4)
        or not np.isfinite(value).all()
        or not np.allclose(value[..., 3, :], [0, 0, 0, 1], atol=1e-8)
        or not np.allclose(
            np.swapaxes(value[..., :3, :3], -1, -2) @ value[..., :3, :3], np.eye(3), atol=1e-6
        )
        or not np.allclose(np.linalg.det(value[..., :3, :3]), 1, atol=1e-6)
    ):
        raise ValueError("right-handed rigid transforms required")
    return value


class UrdfChain:
    """Explicit base-to-tip chain; joint feedback order is never inferred by array size."""

    def __init__(self, path, *, base_link, tip_link):
        self.path = None if isinstance(path, bytes) else Path(path).resolve()
        raw = path if isinstance(path, bytes) else self.path.read_bytes()
        self.sha256 = hashlib.sha256(raw).hexdigest()
        self.root = ET.fromstring(raw)
        by_child = {j.find("child").get("link"): j for j in self.root.findall("joint")}
        chain, seen, link = [], set(), tip_link
        while link != base_link:
            if link in seen or link not in by_child:
                raise ValueError("URDF does not contain the requested acyclic serial chain")
            seen.add(link)
            joint = by_child[link]
            chain.append(joint)
            link = joint.find("parent").get("link")
        self.joints = list(reversed(chain))
        self.base_link, self.tip_link = base_link, tip_link
        self.names, self.origins, self.axes, self.indices, self.kinds = [], [], [], [], []
        for joint in self.joints:
            kind = joint.get("type")
            if kind not in {"fixed", "revolute", "continuous", "prismatic"}:
                raise ValueError("unsupported joint type in calibration chain")
            origin = joint.find("origin")
            xyz = np.fromstring(
                origin.get("xyz", "0 0 0") if origin is not None else "0 0 0", sep=" "
            )
            rpy = np.fromstring(
                origin.get("rpy", "0 0 0") if origin is not None else "0 0 0", sep=" "
            )
            if xyz.shape != (3,) or rpy.shape != (3,) or not np.isfinite([xyz, rpy]).all():
                raise ValueError("invalid URDF joint origin")
            matrix = np.eye(4)
            matrix[:3, :3] = Rotation.from_euler("xyz", rpy).as_matrix()
            matrix[:3, 3] = xyz
            axis_element = joint.find("axis")
            axis = np.fromstring(
                axis_element.get("xyz", "1 0 0") if axis_element is not None else "1 0 0", sep=" "
            )
            if axis.shape != (3,) or not np.isfinite(axis).all() or np.linalg.norm(axis) < 1e-9:
                raise ValueError("invalid URDF joint axis")
            self.origins.append(matrix)
            self.axes.append(axis / np.linalg.norm(axis))
            self.kinds.append(kind)
            self.indices.append(None if kind == "fixed" else len(self.names))
            if kind != "fixed":
                self.names.append(joint.get("name"))
        if not self.names or len(set(self.names)) != len(self.names):
            raise ValueError("nonempty unique movable joints required")

    def parameters(self, *, geometry=False):
        """Exclude first/last joint offsets, which are absorbed by unknown extrinsics."""
        result = []
        for i, index in enumerate(self.indices):
            if index is None or index in (0, len(self.names) - 1):
                continue
            if self.kinds[i] in {"revolute", "continuous"}:
                result.append(
                    dict(
                        name=self.names[index] + ".zero",
                        joint=i,
                        kind="zero",
                        bound=0.0872664626,
                        prior=0.03,
                        unit="rad",
                    )
                )
            length = np.linalg.norm(self.origins[i][:3, 3])
            if geometry and length > 0.02:
                result.append(
                    dict(
                        name=self.joints[i].get("name") + ".length",
                        joint=i,
                        kind="length",
                        bound=0.01,
                        prior=0.003,
                        unit="m",
                    )
                )
        return result

    def forward(self, positions, *, parameters=(), corrections=None):
        q = np.asarray(positions, dtype=float)
        single = q.ndim == 1
        q = np.atleast_2d(q)
        if q.shape[1] != len(self.names) or not np.isfinite(q).all():
            raise ValueError("finite measured joint array must match chain identities")
        delta = np.zeros(len(parameters)) if corrections is None else np.asarray(corrections)
        if delta.shape != (len(parameters),) or not np.isfinite(delta).all():
            raise ValueError("invalid kinematic correction vector")
        origins, offsets = [m.copy() for m in self.origins], np.zeros(len(self.joints))
        for p, change in zip(parameters, delta):
            if p["kind"] == "zero":
                offsets[p["joint"]] += change
            elif p["kind"] == "length":
                xyz = origins[p["joint"]][:3, 3]
                xyz += change * xyz / np.linalg.norm(xyz)
            else:
                raise ValueError("unsupported correction kind")
        result = np.broadcast_to(np.eye(4), (len(q), 4, 4)).copy()
        for i, (origin, axis, index, kind) in enumerate(
            zip(origins, self.axes, self.indices, self.kinds)
        ):
            result = result @ origin
            if index is None:
                continue
            joint = np.broadcast_to(np.eye(4), (len(q), 4, 4)).copy()
            if kind == "prismatic":
                joint[:, :3, 3] = q[:, index, None] * axis
            else:
                joint[:, :3, :3] = Rotation.from_rotvec(
                    (q[:, index] + offsets[i])[:, None] * axis
                ).as_matrix()
            result = result @ joint
        return result[0] if single else result

    def export(self, destination, parameters, corrections):
        """Write an instance URDF; no mesh copies, actuator zero writes or limit changes."""
        destination = Path(destination)
        if destination.exists():
            raise ValueError("corrected URDF destination already exists")
        raw = self.description(parameters, corrections, resolve_meshes=True)
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_bytes(raw)
        return hashlib.sha256(raw).hexdigest()

    def description(self, parameters, corrections, *, resolve_meshes=False):
        """Correct only declared origins; preserve nominal joints, limits and mesh resources."""
        self.forward(np.zeros(len(self.names)), parameters=parameters, corrections=corrections)
        if any(abs(v) > p["bound"] for p, v in zip(parameters, corrections)):
            raise ValueError("correction exceeds the declared identification bounds")
        root = copy.deepcopy(self.root)
        for p, delta in zip(parameters, corrections):
            joint = root.find(f"joint[@name='{self.joints[p['joint']].get('name')}']")
            origin = joint.find("origin")
            if origin is None:
                origin = ET.SubElement(joint, "origin", xyz="0 0 0", rpy="0 0 0")
            if p["kind"] == "length":
                xyz = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
                xyz += delta * xyz / np.linalg.norm(xyz)
                origin.set("xyz", " ".join(format(x, ".15g") for x in xyz))
            else:
                rotation = Rotation.from_euler(
                    "xyz", np.fromstring(origin.get("rpy", "0 0 0"), sep=" ")
                )
                rotation = rotation * Rotation.from_rotvec(self.axes[p["joint"]] * delta)
                origin.set("rpy", " ".join(format(x, ".15g") for x in rotation.as_euler("xyz")))
        # Instance artifacts are local. Preserve references to original vendor resources.
        for mesh in root.iter("mesh"):
            name = mesh.get("filename", "")
            if resolve_meshes and name and "://" not in name:
                if self.path is None:
                    raise ValueError("a source file path is required to resolve relative meshes")
                mesh.set("filename", (self.path.parent / name).resolve().as_uri())
        return ET.tostring(root, encoding="utf-8", xml_declaration=True)


def identify_kinematics(
    chain, joints, board_to_camera, splits, *, camera_to_tip, board_to_base, geometry=False
):
    """Fit only declared training views; keep all held-out residuals and gauge diagnostics."""
    q, optical = np.asarray(joints, dtype=float), rigid(board_to_camera)
    if q.ndim != 2 or len(q) != len(optical) or len(q) != len(splits):
        raise ValueError("matching joint, optical pose and split arrays required")
    fit = np.array([s == "fit" for s in splits])
    validation = np.array([s == "validation" for s in splits])
    if fit.sum() < 12 or validation.sum() < 6 or not np.all(fit | validation):
        raise ValueError("at least 12 fitting and 6 independent validation views required")
    initial_x, initial_y = rigid(camera_to_tip), rigid(board_to_base)
    parameters = chain.parameters(geometry=geometry)

    def poses(values, selected):
        x, y = transform(values[:6]) @ initial_x, transform(values[6:12]) @ initial_y
        f = chain.forward(q, parameters=selected, corrections=values[12:])
        return np.linalg.inv(y) @ f @ x @ optical

    def residual(values, selected, regularize=False):
        errors = poses(values, selected)[fit]
        vector = np.column_stack(
            (errors[:, :3, 3], 0.1 * Rotation.from_matrix(errors[:, :3, :3]).as_rotvec())
        ).ravel()
        if regularize:
            vector = np.r_[vector, [0.001 * v / p["prior"] for p, v in zip(selected, values[12:])]]
        return vector

    def optimize(selected, initial=None):
        bounds = np.r_[
            [0.25] * 3, [0.75] * 3, [0.25] * 3, [0.75] * 3, [p["bound"] for p in selected]
        ]
        x0 = np.zeros(len(bounds)) if initial is None else initial
        return least_squares(
            lambda x: residual(x, selected, bool(selected)),
            x0,
            bounds=(-bounds, bounds),
            x_scale=bounds,
            loss="soft_l1",
            f_scale=0.001,
            max_nfev=500,
            ftol=1e-10,
            xtol=1e-10,
            gtol=1e-10,
        )

    baseline = optimize([])
    # Remove nuisance camera/base freedoms before selecting independent model columns.
    start = np.r_[baseline.x, np.zeros(len(parameters))]
    step = 1e-6
    zero = residual(start, parameters)
    jac = np.column_stack(
        [
            (residual(start + np.eye(len(start))[i] * step, parameters) - zero) / step
            for i in range(len(start))
        ]
    )
    nuisance, model = jac[:, :12], jac[:, 12:]
    projected = model - nuisance @ np.linalg.lstsq(nuisance, model, rcond=1e-8)[0]
    scales = np.array([p["bound"] for p in parameters])
    normalized = projected * scales
    singular = np.linalg.svd(normalized, compute_uv=False)
    rank = int(np.sum(singular > max(1e-8, singular[0] * 1e-5))) if len(singular) else 0
    _, _, pivots = qr(normalized, pivoting=True, mode="economic")
    selected = [parameters[i] for i in sorted(pivots[:rank])]
    fitted = optimize(selected, np.r_[baseline.x, np.zeros(len(selected))])

    def metrics(values, specs, mask):
        errors = poses(values, specs)[mask]
        position = np.linalg.norm(errors[:, :3, 3], axis=1)
        angle = Rotation.from_matrix(errors[:, :3, :3]).magnitude()
        return dict(
            position_rms_m=float(np.sqrt(np.mean(position**2))),
            angle_rms_rad=float(np.sqrt(np.mean(angle**2))),
            score_m=float(np.sqrt(np.mean(position**2 + (0.1 * angle) ** 2))),
            position_errors_m=position.tolist(),
            angle_errors_rad=angle.tolist(),
        )

    before = {
        name: metrics(baseline.x, [], mask)
        for name, mask in (("fit", fit), ("validation", validation))
    }
    after = {
        name: metrics(fitted.x, selected, mask)
        for name, mask in (("fit", fit), ("validation", validation))
    }
    hit_bounds = [
        p["name"] for p, delta in zip(selected, fitted.x[12:]) if abs(delta) >= p["bound"] * 0.98
    ]
    a, b = before["validation"], after["validation"]
    accepted = bool(
        rank
        and fitted.success
        and not hit_bounds
        and b["score_m"] < a["score_m"] * 0.9
        and b["position_rms_m"] <= a["position_rms_m"] * 1.05
        and b["angle_rms_rad"] <= a["angle_rms_rad"] * 1.05
    )
    return dict(
        schema_version=1,
        nominal_urdf_sha256=chain.sha256,
        joint_names=chain.names,
        base_link=chain.base_link,
        tip_link=chain.tip_link,
        geometry=geometry,
        parameters=selected,
        corrections=fitted.x[12:].tolist(),
        baseline_camera_to_tip=(transform(baseline.x[:6]) @ initial_x).tolist(),
        baseline_board_to_base=(transform(baseline.x[6:12]) @ initial_y).tolist(),
        camera_to_tip=(transform(fitted.x[:6]) @ initial_x).tolist(),
        board_to_base=(transform(fitted.x[6:12]) @ initial_y).tolist(),
        baseline=before,
        corrected=after,
        observable_rank=rank,
        singular_values=singular.tolist(),
        unobservable_parameters=[p["name"] for p in parameters if p not in selected],
        at_bounds=hit_bounds,
        optimizer_success=bool(fitted.success),
        validation_improved=accepted,
        physical_accuracy_verified=False,
        gauge="first/last zero offsets held nominal; camera/base transforms jointly fitted",
    )


def evaluate_kinematics(chain, identification, joints, board_to_camera, *, view_ids, source_hashes):
    """Evaluate frozen baseline/corrected models on new images, with no fitting.

    Image identities must be disjoint from the complete identification dataset,
    including its held-out views. Camera intrinsics and installation provenance
    remain the caller's responsibility and must also stay frozen.
    """
    if (
        identification["nominal_urdf_sha256"] != chain.sha256
        or identification["joint_names"] != chain.names
        or identification["base_link"] != chain.base_link
        or identification["tip_link"] != chain.tip_link
    ):
        raise ValueError("frozen identification model or joint identity mismatch")
    q, optical = np.asarray(joints, dtype=float), rigid(board_to_camera)
    count = len(q)
    if q.ndim != 2 or count < 6 or optical.shape != (count, 4, 4):
        raise ValueError("at least six matching independent observations required")
    provenance = identification.get("provenance", {})
    for key, values in (("view_ids", view_ids), ("source_hashes", source_hashes)):
        if (
            not provenance.get(key)
            or len(values) != count
            or len(set(values)) != count
            or set(values) & set(provenance[key])
        ):
            raise ValueError(
                "new validation images must be unique and disjoint from identification"
            )

    def metrics(forward, camera, board):
        errors = np.linalg.inv(rigid(board)) @ forward @ rigid(camera) @ optical
        distance = np.linalg.norm(errors[:, :3, 3], axis=1)
        angle = Rotation.from_matrix(errors[:, :3, :3]).magnitude()
        return dict(
            position_rms_m=float(np.sqrt(np.mean(distance**2))),
            angle_rms_rad=float(np.sqrt(np.mean(angle**2))),
            score_m=float(np.sqrt(np.mean(distance**2 + (0.1 * angle) ** 2))),
            position_errors_m=distance.tolist(),
            angle_errors_rad=angle.tolist(),
        )

    before = metrics(
        chain.forward(q),
        identification["baseline_camera_to_tip"],
        identification["baseline_board_to_base"],
    )
    after = metrics(
        chain.forward(
            q,
            parameters=identification["parameters"],
            corrections=identification["corrections"],
        ),
        identification["camera_to_tip"],
        identification["board_to_base"],
    )
    return dict(
        baseline=before,
        corrected=after,
        identification_sha256=hashlib.sha256(
            json.dumps(identification, sort_keys=True, allow_nan=False).encode()
        ).hexdigest(),
        view_ids=list(view_ids),
        source_hashes=list(source_hashes),
        refitted=False,
        accepted=bool(
            identification["validation_improved"]
            and after["score_m"] < before["score_m"] * 0.9
            and after["position_rms_m"] <= before["position_rms_m"] * 1.05
            and after["angle_rms_rad"] <= before["angle_rms_rad"] * 1.05
        ),
        physical_accuracy_verified=False,
    )
