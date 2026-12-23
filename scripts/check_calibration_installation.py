"""Verify the calibration wheels outside all checkouts, without initializing ROS."""

import subprocess
import sys
import tempfile
from pathlib import Path

VERIFY = """
import sys
from importlib.metadata import distribution
from importlib.resources import files
from pathlib import Path
from robot_calibration import CameraCalibration, CalibrationView, PlanarCalibration
from robot_calibration import restore_calibration_report, evaluate_corner_visits
from robot_calibration.plane_calibration import PlaneSessions
from robot_calibration_ros.center import CalibrationCenter
from robot_calibration_ros.tcp_calibration.sessions import TcpSessions

for package in ("robot_calibration", "robot_calibration_ros", "industry_cv", "industry_cv_ros"):
    assert "site-packages" in Path(sys.modules[package].__file__).parts, package
for method in ("observe", "observe_marker_centers", "inspect_marker_region_codes", "propose_marker_region"):
    assert callable(getattr(CameraCalibration, method))
pattern = {"pattern_id": "grid_board", "parameters": {
    "width": 3, "height": 2, "marker_size": .02, "marker_spacing": .005}}
sequence = CameraCalibration(sys.argv[1], pattern).ordered_corners()
assert len(sequence["corners"]) == 24 and not sequence["motion_authorized"]
dist = distribution("robot-calibration-ros")
entries = {ep.name: ep.value for ep in dist.entry_points if ep.group == "console_scripts"}
resources = files("robot_calibration_ros")
for name in ("tcp_calibration", "plane_calibration", "camera_calibration", "gaussian_reconstruction"):
    module = entries[name + "_node"].split(":")[0]
    assert resources.joinpath(*module.split(".")[1:]).with_suffix(".py").is_file(), module
for name in ("index.html", "tcp.js", "tcp_scene.js", "tcp.css"):
    assert resources.joinpath("tcp_calibration", "web", name).is_file(), name
for name in ("tcp_calibration", "plane_calibration", "calibration", "reconstruction"):
    assert any(str(f).endswith("/launch/" + name + ".launch.py") for f in dist.files), name
for page in ("plane_calibration/index.html", "plane_calibration/plane.css", "plane_calibration/plane.js",
             "calibration/calibration_scene.js", "center/center.html", "center/center.js",
             "center/center.css", "reconstruction/dashboard.html"):
    assert resources.joinpath("profiles", page).is_file(), page
"""

if __name__ == "__main__":
    toolkit = Path(__file__).resolve().parents[1] / "third_party/camera_calibration_toolkit"
    with tempfile.TemporaryDirectory() as folder:
        subprocess.run([sys.executable, "-I", "-c", VERIFY, str(toolkit)], cwd=folder, check=True)
    print("Installed calibration, ROS assets and native board geometry passed.")
