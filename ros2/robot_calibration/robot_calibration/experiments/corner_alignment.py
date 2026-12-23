"""Explicit candidate-axis corner alignment, followed by a bounded contact test.

No controller frame is installed. Optical model convergence and spring contact
are separate results; neither establishes independent physical centering.
"""

import copy
import hashlib
import json
import time
from pathlib import Path

import cv2
import numpy as np
from industry_cv import estimate_board_pose, filter_board_observation
from robot_application_toolkit.tool_geometry import pose_matrix

from robot_calibration import contact_axis_target

from .acquisition import AcquisitionFault, ObservationRejected, Sampler, pose_distance
from .contact import ContactSampler, probe_direction, validate_contact_plan
from .contact_planes import image_mask
from .marker_identity_runtime import MarkerIdentityRuntime


def checked_file(definition):
    path = Path(definition["path"])
    if hashlib.sha256(path.read_bytes()).hexdigest() != definition["sha256"]:
        raise ValueError("corner alignment source hash changed")
    return path


def marker_center_reference(reference, marker_id):
    """Resolve one detected marker from frozen native geometry, never pixel averaging."""
    sequence = reference["corner_sequence"]
    corners = sequence["corners"]
    target = reference["target"]
    if (
        reference.get("task") != "marker_center_touch"
        or reference.get("status") != "candidate_only"
        or type(marker_id) is not int
        or not 0 <= marker_id < len(corners) // 4
        or len(corners) % 4
        or [row["index"] for row in corners] != list(range(len(corners)))
        or sequence["pattern"]["pattern_id"] != "grid_board"
        or sequence["pattern_sha256"] != reference["pattern_sha256"]
        or sequence["order"] != "camera_calibration_toolkit.generate_object_points"
        or sequence["units"] != "m"
        or target is None
        or target["marker_id"] != marker_id
        or target["frame"] != "board"
    ):
        raise ValueError("marker target must match a frozen native grid identity")
    indices = list(range(marker_id * 4, marker_id * 4 + 4))
    geometry = np.array([corners[i]["board_point_m"] for i in indices], dtype=float)
    proposed = np.asarray(target["board_point_m"], dtype=float)
    if (
        geometry.shape != (4, 3)
        or proposed.shape != (3,)
        or not np.isfinite(geometry).all()
        or not np.isfinite(proposed).all()
        or not np.allclose(proposed, geometry.mean(axis=0), rtol=0, atol=1e-8)
    ):
        raise ValueError("marker center differs from frozen native board geometry")
    for role in ("wrist", "fixed"):
        observation = reference["cameras"][role]["observation"]
        ids = observation.get("corner_indices", [])
        if (
            observation["pattern_sha256"] != reference["pattern_sha256"]
            or len(ids) != len(set(ids))
            or not set(indices).issubset(ids)
        ):
            raise ValueError("marker reference requires four identified corners in both cameras")
        objects = np.asarray(observation["object_points_m"], dtype=float)
        if objects.shape != (len(ids), 3) or not np.allclose(
            objects[[ids.index(i) for i in indices]], geometry, rtol=0, atol=1e-8
        ):
            raise ValueError("marker observation geometry differs from native board")
    return geometry.mean(axis=0)


def require_marker_visible(observation, marker_id, pattern_sha256, image_size):
    """Require the selected top-view marker before each alignment decision."""
    ids = observation.get("corner_indices", [])
    if (
        observation.get("found") is not True
        or observation.get("pattern_sha256") != pattern_sha256
        or observation.get("image_size") != image_size
        or len(ids) != len(set(ids))
        or not set(range(marker_id * 4, marker_id * 4 + 4)).issubset(ids)
    ):
        raise AcquisitionFault(
            "selected marker disappeared or top-view identity/resolution changed"
        )


def checked_marker_board(plan, calibration):
    """Check the frozen target against the detector before opening runtime clients."""
    config = plan.get("corner_alignment", {})
    if "native_marker_id" not in config:
        return None
    reference = json.loads(checked_file(config["target_reference"]).read_text())
    marker_center_reference(reference, config["native_marker_id"])
    if calibration.ordered_corners() != reference["corner_sequence"]:
        raise ValueError("marker reference differs from the current native board geometry")
    inputs = checked_marker_identity_inputs(plan, reference)
    if inputs is not None:
        MarkerIdentityRuntime(calibration, inputs, config["native_marker_id"])
    return reference


def checked_marker_identity_inputs(plan, target_reference):
    """Optional partial-code policy must be bound explicitly to this task and source."""
    config = plan["corner_alignment"]
    if "marker_identity" not in config:
        return None
    binding = config["marker_identity"]
    if (
        plan.get("sampling_mode") != "marker_contact"
        or "native_marker_id" not in config
        or not isinstance(binding, dict)
        or set(binding) != {"reference", "intrinsics", "image_topic", "health_topic"}
        or plan.get("camera_mode", "hardware") != "hardware"
        or binding["image_topic"] != plan.get("camera_topics", {}).get("fixed")
        or binding["health_topic"] != plan.get("camera_health_topics", {}).get("fixed")
    ):
        raise ValueError("marker identity requires explicit fixed-camera task source binding")
    reference = json.loads(checked_file(binding["reference"]).read_text())
    intrinsics = json.loads(checked_file(binding["intrinsics"]).read_text())
    evidence = reference["evidence"]
    context = evidence["context"]
    if (
        evidence["marker_id"] != config["native_marker_id"]
        or context["camera_id"] != binding["image_topic"]
        or context["pattern_sha256"] != target_reference["pattern_sha256"]
        or intrinsics["image_size"]
        != target_reference["cameras"]["fixed"]["observation"]["image_size"]
    ):
        raise ValueError("marker identity reference differs from frozen task target or camera")
    return {
        "reference": reference,
        "intrinsics": intrinsics,
        "reference_file_sha256": binding["reference"]["sha256"],
        "intrinsics_file_sha256": binding["intrinsics"]["sha256"],
        "source": {
            "image_topic": binding["image_topic"],
            "health_topic": binding["health_topic"],
            "mode": "hardware",
        },
    }


def load_corner_inputs(plan):
    """Validate frozen evidence and bounds without opening hardware."""
    config = plan["corner_alignment"]
    contact = validate_contact_plan(plan)
    if type(config.get("align_current_hold", False)) is not bool:
        raise ValueError("align_current_hold must be boolean")
    if config.get("align_current_hold") and (
        len(plan["waypoints"]) != 1
        or pose_distance(plan["start"], plan["waypoints"][0]["pose"]) != (0.0, 0.0)
    ):
        raise ValueError("current-hold alignment requires one unchanged starting pose")
    if (
        contact.get("approach_mode") != "tool_axis"
        or contact.get("retraction_only")
        or contact.get("additional_hold_steps_m")
    ):
        raise ValueError("corner alignment requires a plain bounded tool-axis probe")
    files = {
        key: checked_file(config[key])
        for key in (
            "camera_solution",
            "contact_solution",
            "mask",
            "target_reference",
            "free_reference",
        )
    }
    camera, candidate, mask, reference = (
        json.loads(files[key].read_text())
        for key in ("camera_solution", "contact_solution", "mask", "target_reference")
    )
    checked_marker_identity_inputs(plan, reference)
    if (
        candidate["camera_solution_sha256"] != config["camera_solution"]["sha256"]
        or camera["frames"] != plan["frames"]
        or candidate["frames"] != plan["frames"]
        or reference["pattern_sha256"] != camera["pattern_sha256"]
    ):
        raise ValueError("corner alignment evidence has inconsistent provenance")
    geometry = candidate["tracking_geometry"]
    if any(contact.get(key) != geometry[key] for key in ("image_size", "moving_roi", "fixed_roi")):
        raise ValueError("corner alignment spring tracking geometry differs")
    if contact.get("preview_resampling", "linear") != geometry["resampling"]:
        raise ValueError("corner alignment spring resampling differs")
    if contact.get("fixed_verification_rois", []) != geometry.get("fixed_verification_rois", []):
        raise ValueError("corner alignment fixed spring references differ")
    model = candidate["spring_contact_model"]
    mount = np.asarray(camera["hand_eye"]["cam2end_matrix"])
    if not np.allclose(mount[:3, :3] @ model["contact_axis_camera"], [0, 0, 1], atol=1e-6):
        raise ValueError("contact candidate axis differs from tool-axis probe")
    if "native_marker_id" in config:
        if (
            plan.get("sampling_mode") != "marker_contact"
            or any(key in config for key in ("native_corner_index", "marker_id", "corner_index"))
            or config.get("require_complete_sequence", False)
        ):
            raise ValueError("marker contact must name one marker center, without corner selection")
        if any(
            any(key in entry for key in ("native_corner_index", "native_marker_id"))
            for entry in plan["waypoints"]
        ):
            raise ValueError("marker contact waypoints cannot override the frozen target")
        target = marker_center_reference(reference, config["native_marker_id"])
    elif plan.get("sampling_mode") == "marker_contact":
        raise ValueError("marker contact requires native_marker_id")
    elif "native_corner_index" in config:
        sequence = reference["corner_sequence"]
        corners = sequence["corners"]
        index = config["native_corner_index"]
        if (
            sequence["pattern_sha256"] != camera["pattern_sha256"]
            or sequence["order"] != "camera_calibration_toolkit.generate_object_points"
            or sequence["units"] != "m"
            or [row["index"] for row in corners] != list(range(len(corners)))
            or type(index) is not int
            or not 0 <= index < len(corners)
        ):
            raise ValueError("native corner identity or frozen board order differs")
        target = np.asarray(corners[index]["board_point_m"], dtype=float)
        order = [p.get("native_corner_index", index) for p in plan["waypoints"]]
        if any(type(i) is not int or not 0 <= i < len(corners) for i in order):
            raise ValueError("waypoint native corner identity is outside the frozen board")
        complete = config.get("require_complete_sequence", False)
        if type(complete) is not bool:
            raise ValueError("require_complete_sequence must be boolean")
        if complete and order != list(range(len(corners))):
            raise ValueError("complete corner visits must follow every native corner in order")
    else:
        marker, corner = config["marker_id"], config["corner_index"]
        observation = reference["observation"]
        if (
            type(marker) is not int
            or type(corner) is not int
            or not 0 <= corner < 4
            or marker not in observation["point_ids"]
            or len(set(observation["point_ids"])) != len(observation["point_ids"])
        ):
            raise ValueError("corner identity must occur in the frozen observed board")
        points = np.asarray(observation["object_points_m"])
        if points.shape != (4 * len(observation["point_ids"]), 3):
            raise ValueError("invalid target reference correspondence shape")
        target = points[4 * observation["point_ids"].index(marker) + corner]
    # Also validates the candidate vectors, rigid pose and target plane.
    synthetic = np.eye(4)
    synthetic[2, 3] = 0.2
    contact_axis_target(synthetic, model["tip_camera_m"], model["contact_axis_camera"], target)
    for key, low, high in (
        ("gain", 0.1, 0.5),
        ("step_limit_m", 0.00005, 0.00075),
        ("total_limit_m", 0.0001, 0.006),
        ("error_limit_m", 0.0001, 0.004),
        ("tolerance_m", 0.00005, 0.0002),
        ("minimum_gap_m", 0.0015, 0.005),
        ("maximum_gap_m", 0.003, 0.007),
    ):
        value = config[key]
        if not np.isfinite(value) or not low <= value <= high:
            raise ValueError("invalid corner alignment " + key)
    if (
        config["minimum_gap_m"] >= config["maximum_gap_m"]
        or config["maximum_gap_m"] >= contact["stroke_m"]
        or type(config["iterations"]) is not int
        or not 2 <= config["iterations"] <= 16
    ):
        raise ValueError("invalid corner gap or iteration bounds")
    image = cv2.imread(str(files["free_reference"]))
    if image is None or list(image.shape[1::-1]) != contact["image_size"]:
        raise ValueError("invalid frozen free-spring reference image")
    return (
        camera,
        candidate,
        image_mask(mask, camera["wrist_intrinsics"]["image_size"]),
        target,
        image,
    )


def corner_corrected_pose(state, geometry, mount, origin, plan):
    """Integrate bounded translation into a nearby hold, never reset to encoder FK."""
    config = plan["corner_alignment"]
    command = state.get("target_tcp_pose")
    if command is None or any(
        value > bound
        for value, bound in zip(pose_distance(command, state["tcp_pose"]), (0.0015, 0.01))
    ):
        raise AcquisitionFault("corner correction requires a nearby commanded hold")
    delta = np.asarray(geometry["translation_camera_m"]) * config["gain"]
    delta *= min(1.0, config["step_limit_m"] / max(float(np.linalg.norm(delta)), 1e-15))
    rotation = pose_matrix(state["tcp_pose"])[:3, :3] @ np.asarray(mount)[:3, :3]
    pose = copy.deepcopy(command)
    pose["position"] = (np.asarray(command["position"]) + rotation @ delta).tolist()
    distance, angle = pose_distance(pose, origin)
    if distance > config["total_limit_m"] or angle > 0.01:
        raise AcquisitionFault("corner correction exceeds total excursion")
    bottom = np.asarray(pose["position"]) + plan["contact"]["stroke_m"] * probe_direction(
        pose, plan["contact"]
    )
    for position in (pose["position"], bottom):
        if np.any(np.asarray(position) < plan["workspace_min"]) or np.any(
            np.asarray(position) > plan["workspace_max"]
        ):
            raise AcquisitionFault("corner correction or its probe leaves workspace")
    return pose


class CornerAlignmentSampler(ContactSampler):
    owner = "station_corner_calibration"

    def __init__(self, robot, cameras, toolkit, plan, directory, *, overview=None):
        self.camera, self.candidate, self.mask, self.target, self.free_reference = (
            load_corner_inputs(plan)
        )
        if toolkit.config_sha256 != self.camera["pattern_sha256"]:
            raise ValueError("corner board configuration changed")
        self.marker_reference = (
            checked_marker_board(plan, toolkit.calibration)
            if "native_marker_id" in plan["corner_alignment"]
            else None
        )
        identity_inputs = checked_marker_identity_inputs(plan, self.marker_reference)
        self.marker_identity_runtime = (
            MarkerIdentityRuntime(
                toolkit.calibration, identity_inputs, plan["corner_alignment"]["native_marker_id"]
            )
            if identity_inputs is not None
            else None
        )
        self.alignment_active = False
        super().__init__(robot, cameras, toolkit, plan, directory, overview=overview)
        self.report["corner_alignment"] = []
        self.report["physical_corner_centering_verified"] = False
        self.report["controller_frame_installed"] = False
        if self.marker_reference is not None:
            self.report["target_kind"] = "marker_center"
            self.report["native_marker_id"] = plan["corner_alignment"]["native_marker_id"]
            self.report["physical_marker_centering_verified"] = False
        self.native_targets = None
        if "native_corner_index" in plan["corner_alignment"]:
            reference = json.loads(
                checked_file(plan["corner_alignment"]["target_reference"]).read_text()
            )
            self.native_targets = reference["corner_sequence"]["corners"]
            self.report["requested_native_corner_order"] = [
                point.get("native_corner_index", plan["corner_alignment"]["native_corner_index"])
                for point in plan["waypoints"]
            ]
        self.save()

    def snapshot(self, label, reference=None):
        image, row = super().snapshot(label, reference)
        if self.alignment_active and row["spring"] is not None:
            if abs(row["spring"]["compression_px"]) > 1:
                raise AcquisitionFault("spring is not free during corner alignment; hold required")
        return image, row

    def move(self, pose, label):
        if "native_marker_id" in self.plan["corner_alignment"]:
            # Validate the frozen target before the first approach too, not only
            # after arriving at the local correction pose. Failed observation
            # exits through the normal owned-stop cleanup; no approach is sent.
            Sampler.capture(self, {"id": label + "-target-check", "pose": self.state()["tcp_pose"]})
            self.check_marker_sample(self.report["samples"][-1])
        if not self.plan["corner_alignment"].get("align_current_hold"):
            return super().move(pose, label)
        state = self.state()
        if state["mode"] != "idle" or any(
            value > bound
            for value, bound in zip(pose_distance(pose, state["tcp_pose"]), (0.0003, 0.003))
        ):
            raise AcquisitionFault("current hold changed before corner observation")
        self.report["moves"].append(
            {"id": label, "hardware_command_sent": False, "measured_pose": state["tcp_pose"]}
        )
        self.save()

    def check_marker_sample(self, sample):
        if "marker_identity" in self.plan["corner_alignment"]:
            result = self.marker_identity_runtime.check(
                sample, self.directory, self.cameras["fixed"]
            )
            self.report.setdefault("marker_identity_checks", []).append(result)
            self.save()
            if result["status"] == "rejected":
                raise AcquisitionFault(result["rejection_reason"])
            return result
        require_marker_visible(
            sample["cameras"]["fixed"]["observation"],
            self.plan["corner_alignment"]["native_marker_id"],
            self.camera["pattern_sha256"],
            self.marker_reference["cameras"]["fixed"]["observation"]["image_size"],
        )
        return {"status": "native_corners", "native_target_corners_observed": True}

    def alignment_geometry(self, sample):
        intrinsics = self.camera["wrist_intrinsics"]
        model = self.candidate["spring_contact_model"]
        raw = sample["cameras"]["wrist"]["observation"]
        if raw["image_size"] != intrinsics["image_size"]:
            raise AcquisitionFault("corner image resolution changed")
        observation = filter_board_observation(raw, self.mask)
        if observation["count"] < 12:
            raise AcquisitionFault("corner alignment lacks twelve unmasked board corners")
        fit = estimate_board_pose(
            observation, intrinsics["camera_matrix"], intrinsics["distortion_coefficients"]
        )
        if fit["reprojection_rms_px"] > 1:
            raise AcquisitionFault("corner board pose exceeds one pixel RMS")
        geometry = contact_axis_target(
            fit["board_to_camera"],
            model["tip_camera_m"],
            model["contact_axis_camera"],
            self.target,
        )
        if geometry["axis_normal_cosine"] > -0.5:
            raise AcquisitionFault("contact approach exceeds sixty degrees to the plane")
        return observation, fit, geometry

    def monitored_move(self, pose, label, reference, *, descent, speed_m_s=None):
        if descent and "native_marker_id" in self.plan["corner_alignment"]:
            # Free-spring checks take time after convergence. Recheck the target
            # and optical alignment immediately before committing to descent.
            Sampler.capture(
                self,
                {"id": label.replace(":", "-") + "-target-check", "pose": self.state()["tcp_pose"]},
            )
            sample = self.report["samples"][-1]
            self.check_marker_sample(sample)
            _, fit, geometry = self.alignment_geometry(sample)
            config = self.plan["corner_alignment"]
            if (
                geometry["tangential_error_m"] > config["tolerance_m"]
                or not config["minimum_gap_m"] <= geometry["axial_gap_m"] <= config["maximum_gap_m"]
            ):
                raise AcquisitionFault("marker alignment changed before descent")
            state = self.state()
            if state["mode"] != "idle" or any(
                value > bound
                for value, bound in zip(
                    pose_distance(state["tcp_pose"], sample["after"]["tcp_pose"]),
                    (0.0002, 0.002),
                )
            ):
                raise AcquisitionFault("robot changed pose before marker descent")
            self.report.setdefault("marker_descent_checks", []).append(
                {"sample_id": sample["id"], "geometry": geometry, "board_pose": fit}
            )
            self.save()
        return super().monitored_move(pose, label, reference, descent=descent, speed_m_s=speed_m_s)

    def await_alignment_hold(self, movement):
        # ROS stop acknowledgement can precede its ROS publication. Wait only
        # for this motion, retaining fresh-state/lease checks on every iteration.
        deadline = time.monotonic() + 1
        while True:
            state = self.state()
            if (state.get("motion") or {}).get("id") != movement["command"]["id"]:
                raise AcquisitionFault("alignment motion replaced before hold acknowledgement")
            if state["mode"] == "idle":
                return self.confirm_owned_hold(movement)
            if time.monotonic() >= deadline:
                raise AcquisitionFault("alignment hold acknowledgement timed out")
            time.sleep(0.01)

    def capture(self, entry, attempt=0):
        config = dict(self.plan["corner_alignment"])
        if getattr(self, "native_targets", None) is not None:
            index = entry.get("native_corner_index", config["native_corner_index"])
            config["native_corner_index"] = index
            self.target = np.asarray(self.native_targets[index]["board_point_m"])
        origin = copy.deepcopy(self.state()["tcp_pose"])
        stable = 0
        self.alignment_active = True
        try:
            for iteration in range(config["iterations"]):
                self.snapshot(entry["id"] + ":align_check", self.free_reference)
                observed = {"id": f"{entry['id']}-align{iteration:02}", "pose": origin}
                # Retry images, never restart an interrupted physical alignment.
                for retry in range(4):
                    try:
                        Sampler.capture(self, observed, retry)
                        break
                    except ObservationRejected as exc:
                        self.report.setdefault("rejected_observations", []).append(
                            {"id": observed["id"], "attempt": retry, "reason": str(exc)}
                        )
                        self.save()
                        if retry == 3:
                            raise AcquisitionFault("corner observation remained unstable") from exc
                sample = self.report["samples"][-1]
                identity = None
                if "native_marker_id" in config:
                    identity = self.check_marker_sample(sample)
                observation, fit, geometry = self.alignment_geometry(sample)
                row = {
                    "id": entry["id"],
                    "native_corner_index": config.get("native_corner_index"),
                    "native_marker_id": config.get("native_marker_id"),
                    "iteration": iteration,
                    "sample_id": sample["id"],
                    "geometry": geometry,
                    "board_pose": fit,
                    "target_directly_observed": (
                        identity["native_target_corners_observed"]
                        if "native_marker_id" in config
                        else config["native_corner_index"] in observation.get("corner_indices", [])
                        if "native_corner_index" in config
                        else config["marker_id"] in observation.get("point_ids", [])
                    ),
                    "marker_identity_status": identity["status"] if identity else None,
                    "converged": False,
                }
                self.report["corner_alignment"].append(row)
                self.save()
                if (
                    not config["minimum_gap_m"]
                    <= geometry["axial_gap_m"]
                    <= config["maximum_gap_m"]
                ):
                    raise AcquisitionFault(
                        "corner axial gap outside planned free approach interval"
                    )
                if geometry["tangential_error_m"] > config["error_limit_m"]:
                    raise AcquisitionFault("corner discrepancy exceeds local correction interval")
                self.snapshot(entry["id"] + ":align_check", self.free_reference)
                state = self.state()
                if state["mode"] != "idle" or any(
                    value > bound
                    for value, bound in zip(
                        pose_distance(state["tcp_pose"], sample["after"]["tcp_pose"]),
                        (0.0002, 0.002),
                    )
                ):
                    raise AcquisitionFault("robot changed pose after corner image")
                error = geometry["tangential_error_m"]
                print(
                    entry["id"], "axis intersection error", round(error * 1000, 3), "mm", flush=True
                )
                stable = stable + 1 if error <= config["tolerance_m"] else 0
                if stable >= 2:
                    row["converged"] = True
                    self.save()
                    break
                if stable or iteration == config["iterations"] - 1:
                    continue
                target = corner_corrected_pose(
                    state, geometry, self.camera["hand_eye"]["cam2end_matrix"], origin, self.plan
                )
                movement = self.monitored_move(
                    target,
                    observed["id"] + ":correct",
                    self.free_reference,
                    descent=False,
                    speed_m_s=0.001,
                )
                self.await_alignment_hold(movement)
            if stable < 2:
                raise AcquisitionFault("corner alignment did not converge; no contact attempted")
        finally:
            self.alignment_active = False
        super().capture(entry, attempt)
