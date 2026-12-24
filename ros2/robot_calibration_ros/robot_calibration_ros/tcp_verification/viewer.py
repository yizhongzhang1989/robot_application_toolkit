"""Read-only ROS discovery, images and model assets for the verification page."""

import json
import re
from importlib.resources import files

from robot_calibration_ros.calibration.assets import viewer_asset

from ..calibration.console import CalibrationConsole


def reply(content):
    return 200, json.dumps(content, allow_nan=False).encode(), "application/json"


def compact_state(robot):
    s = robot.get("state")
    return dict(
        id=robot["id"],
        state=None
        if not s
        else {
            k: s.get(k)
            for k in (
                "connected",
                "errors",
                "timestamp",
                "frames",
                "joint_names",
                "positions",
                "tcp_pose",
                "feedback_frozen",
                "recovery_required",
                "stop_unconfirmed",
                "instance_id",
            )
        },
    )


class VerificationViewer(CalibrationConsole):
    detection_enabled = False
    observation_topic = "tcp_verification/observation"

    def __init__(self, node, backend):
        self.backend = backend
        self.tools = backend.source.tools
        super().__init__(node=node, **backend.source.viewer_options())
        self._start()

    def options(self):
        state = self.state(details=False)
        bindings = self.backend.source.bindings()
        tools = self.tools.read()[self.mode]
        catalog = self.backend.catalog
        active = catalog.read_active()
        setups = sorted({v["setup_id"] for v in catalog.versions() if not v.get("invalid")})
        robots = []
        for r in state["robots"]:
            key = r["id"]
            model = r.get("info") or {}
            robots.append(
                dict(
                    id=key,
                    instance=(r.get("state") or {}).get("instance_id"),
                    model_url=r.get("model_url"),
                    model_source=r.get("model_source"),
                    model_error=r.get("model_error"),
                    info={"angle_offsets": model.get("angle_offsets") or []},
                    bound=key in bindings,
                    tools={
                        name: entry.get("provenance", {}).get("setup_id")
                        for name, entry in tools.get(key, {}).get("entries", {}).items()
                    },
                )
            )
        pending = {
            key: item for key, ns in bindings.items() if (item := self.backend.interrupted(key, ns))
        }
        return dict(
            robots=robots,
            cameras=[v["id"] for v in state["cameras"]],
            setups=setups,
            pending=pending,
            active=active,
        )

    def read(self, path):
        if path == "/api/verify/equipment":
            return reply(self.options())
        if path == "/api/verify/live":
            return reply([compact_state(r) for r in self.live()["robots"]])
        if path.startswith("/calibration-assets/") or re.fullmatch(
            r"/api/calibration/cameras/[A-Za-z0-9_-]{1,80}/preview\.jpg", path
        ):
            return self.get(path)
        return None


def simulation_asset(path, assets=None):
    if path == "/calibration-assets/web/calibration_scene.js":
        source = files("robot_calibration_ros").joinpath(
            "profiles/calibration/calibration_scene.js"
        )
        return 200, source.read_bytes(), "text/javascript"
    if path.startswith("/calibration-assets/vendor/"):
        return viewer_asset(path, assets or {}, {})
    return None
