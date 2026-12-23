"""Current submodule acquisition using the existing leased/stoppable sampler."""

import argparse
import copy
import json
import re
from contextlib import ExitStack
from pathlib import Path

from industry_cv_ros.image_source import RosImageSource

from robot_calibration import CameraCalibration

from .acquisition import Sampler, validate_plan


class BoardObserver:
    """Adapt the public native-corner observation to the station recorder contract."""

    def __init__(self, calibration):
        self.calibration = calibration
        self.config_sha256 = calibration.pattern_sha256

    def detect(self, image):
        return self.calibration.observe(image)


def prepare_plan(plan, *, execute=False, station_id=None):
    plan = copy.deepcopy(plan)
    if not isinstance(plan.get("robot_namespace"), str) or not re.fullmatch(
        r"(/[A-Za-z_][A-Za-z0-9_]*)+", plan["robot_namespace"]
    ):
        raise ValueError("robot_namespace must name the ROS controller")
    if plan.get("sampling_mode", "record_only") not in {
        "record_only",
        "visual_refinement",
        "contact_probe",
        "corner_contact",
        "marker_contact",
    }:
        raise ValueError("unsupported calibration sampling mode")
    if plan.get("sampling_mode") == "corner_contact" and "native_corner_index" not in plan.get(
        "corner_alignment", {}
    ):
        raise ValueError("current corner capture requires native board corner indices")
    if plan.get("sampling_mode") == "marker_contact" and "native_marker_id" not in plan.get(
        "corner_alignment", {}
    ):
        raise ValueError("marker capture requires an explicit frozen native marker identity")
    roles = ("wrist", "fixed", "overview")
    if not station_id and not ("camera_topics" in plan and "camera_health_topics" in plan):
        raise ValueError("explicit camera and health topics or a station ID are required")
    topics = plan.setdefault(
        "camera_topics", {role: f"/{station_id}/cameras/{role}/image_raw" for role in roles}
    )
    health_topics = plan.setdefault(
        "camera_health_topics",
        {role: f"/{station_id}/components/{role}/health" for role in roles},
    )
    for collection in (topics, health_topics):
        if (
            set(collection) != set(roles)
            or len(set(collection.values())) != 3
            or not all(
                isinstance(t, str) and re.fullmatch(r"(/[A-Za-z_][A-Za-z0-9_]*)+", t)
                for t in collection.values()
            )
        ):
            raise ValueError("all three cameras require distinct absolute ROS topics")
    mode = plan.setdefault("camera_mode", "hardware")
    if mode not in {"hardware", "sim"} or (execute and mode != "hardware"):
        raise ValueError("real execution requires hardware camera mode")
    if plan.get("wrist_decoder_threads") is not None:
        raise ValueError("decoder-thread experiments are not part of this capture entry")
    if plan.get("overview_capture"):
        raise ValueError("configure camera capture in sensors.launch.py, not in the consumer")
    for point in plan["waypoints"]:
        if point.get("split") not in ("fit", "validation"):
            raise ValueError("each waypoint needs an explicit fit or validation split")
    if execute and plan.get("motor_velocity_limit_rad_s") is None:
        raise ValueError("explicit motor velocity monitoring is required for execution")
    return validate_plan(plan)


def export_manifest(sampler, calibration):
    """Only successful, measured captures become entries; failures stay in report.json."""
    roles = {p["id"]: p["split"] for p in sampler.plan["waypoints"]}
    manifest = {
        "mode": "eye_in_hand",
        "image_transport": "ROS sensor_msgs/Image",
        "camera_mode": sampler.plan.get("camera_mode", "hardware"),
        "pattern": calibration.pattern_config,
        "source_status": sampler.report["status"],
        "scope": "measured controller TCP; stationary series are not independent returns",
        "views": [
            {
                "id": s["id"],
                "image": s["cameras"]["wrist"]["image"],
                "split": roles.get(s["id"], "validation"),
                "end_to_base": s["tcp_to_base"],
            }
            for s in sampler.report["samples"]
        ],
    }
    (sampler.directory / "calibration-manifest.json").write_text(json.dumps(manifest, indent=2))
    return manifest


def main(*, station_id=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plan", required=True)
    parser.add_argument("--directory", required=True)
    parser.add_argument("--toolkit-root", required=True)
    choice = parser.add_mutually_exclusive_group(required=True)
    choice.add_argument("--check", action="store_true")
    choice.add_argument("--execute", action="store_true")
    choice.add_argument("--observe", type=int, metavar="COUNT")
    args = parser.parse_args()
    if args.observe is not None and not 1 <= args.observe <= 300:
        parser.error("--observe must be within 1..300")
    plan = prepare_plan(
        json.loads(Path(args.plan).read_text()), execute=args.execute, station_id=station_id
    )
    plan["toolkit_root"] = str(Path(args.toolkit_root).resolve())
    calibration = CameraCalibration(
        args.toolkit_root, json.loads(Path(plan["pattern_config"]).read_text())
    )
    if plan.get("sampling_mode") == "marker_contact":
        from .corner_alignment import checked_marker_board

        checked_marker_board(plan, calibration)
    if args.check:
        print(
            json.dumps(
                {"valid": True, "waypoints": len(plan["waypoints"]), "hardware_executed": False}
            )
        )
        return
    from robot_application_toolkit.ros_state import RosRobotClient

    sampler = None
    with ExitStack() as stack:
        robot = stack.enter_context(RosRobotClient(namespace=plan["robot_namespace"]))
        sources = {
            role: stack.enter_context(
                RosImageSource(
                    plan["camera_topics"][role],
                    plan["camera_health_topics"][role],
                    mode=plan["camera_mode"],
                )
            )
            for role in ("wrist", "fixed", "overview")
        }
        cameras = {role: sources[role] for role in ("wrist", "fixed")}
        overview = sources["overview"]
        overview.read(timeout_s=8, max_age_s=0.4)
        sampler_class = Sampler
        if args.observe is None:
            if plan.get("sampling_mode") == "visual_refinement":
                from .visual_refinement import VisualRefinementSampler

                sampler_class = VisualRefinementSampler
            elif plan.get("sampling_mode") == "contact_probe":
                from .contact import ContactSampler

                sampler_class = ContactSampler
            elif plan.get("sampling_mode") in {"corner_contact", "marker_contact"}:
                from .corner_alignment import CornerAlignmentSampler

                sampler_class = CornerAlignmentSampler
        sampler = sampler_class(
            robot, cameras, BoardObserver(calibration), plan, args.directory, overview=overview
        )
        try:
            if args.observe is not None:
                sampler.observe(args.observe)
            else:
                sampler.run()
        finally:
            export_manifest(sampler, calibration)


if __name__ == "__main__":
    main()
