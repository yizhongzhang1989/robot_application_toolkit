"""Portable geometry, source wiring and dependency boundaries; no robot commands."""

import json
import subprocess
import sys

import pytest
from robot_calibration_ros.tcp_verification.backend import load_backend
from robot_calibration_ros.tcp_verification.geometry import cartesian_route
from robot_calibration_ros.tcp_verification.node import Rehearsal
from robot_calibration_ros.tcp_verification.recipe import DEFAULTS
from robot_calibration_ros.tcp_verification.rounded import rounded_route
from robot_calibration_ros.tcp_verification.source import FileSource


def source(tmp_path):
    config = dict(
        schema_version=1,
        station_id="cell_b",
        data_dir="runs",
        calibration_dir="calibrations",
        tcp_catalog="tcp.json",
        camera_toolkit_root="camera-toolkit",
        bindings_file="bindings.json",
        adapter="m1pro",
        overview=dict(device=0),
    )
    path = tmp_path / "verification.json"
    path.write_text(json.dumps(config))
    bindings = dict(station_id="cell_b", mode="hardware", controllers=dict(robot_b="/robot_b"))
    (tmp_path / "bindings.json").write_text(json.dumps(bindings))
    return FileSource.load(path), bindings


def test_paths_and_live_bindings_are_explicit_and_no_device_is_opened(tmp_path):
    s, binding = source(tmp_path)
    assert s.station == "cell_b"
    assert s.root == tmp_path / "runs"
    assert s.catalog.root == tmp_path / "calibrations"
    assert s.tools.path == tmp_path / "tcp.json"
    assert s.bindings() == {"robot_b": "/robot_b"}
    assert s.defaults["robot"] == "robot"
    assert not s.root.exists()
    for bad in (
        dict(binding, station_id="another_cell"),
        dict(binding, mode="sim"),
        dict(binding, controllers={"robot_b": "/b", "robot_c": "/b"}),
        dict(binding, controllers={"robot_b": "/bad name"}),
    ):
        s.bindings_file.write_text(json.dumps(bad))
        with pytest.raises(ValueError):
            s.bindings()
    s.config_file.write_text(s.config_file.read_text() + "\n")
    with pytest.raises(ValueError, match="configuration changed"):
        s.watch_paths()


def test_unsupported_adapter_never_falls_back_to_simulation(tmp_path):
    s, _ = source(tmp_path)
    with pytest.raises(ValueError, match="No unique installed"):
        load_backend("nonexistent_driver", s)


def test_cartesian_plan_preserves_non_scara_orientation_and_ids():
    p = Rehearsal().preview(DEFAULTS, None).plan
    quaternion = [0.5, -0.5, 0.5, 0.5]
    steps = cartesian_route(p["board"], p["start_tcp_m"], quaternion)
    assert len([s for s in steps if s["phase"] == "position"]) == 20
    assert all(s["orientation"] == quaternion and "positions" not in s for s in steps)
    assert steps[-1]["tcp_m"] == p["start_tcp_m"]
    assert p["board"]["targets"][0]["point_m"] == p["board"]["reference"]["xyz"][0]


@pytest.mark.parametrize("route", [cartesian_route, rounded_route])
@pytest.mark.parametrize("home", [[0.30, 0.02, 0.08], [0.27, -0.02, 0.08]])
def test_visit_order_is_native_even_when_the_start_is_closest_to_a_later_point(route, home):
    points = [[0.25, 0, 0.02], [0.30, 0, 0.02], [0.25, 0.02, 0.02], [0.30, 0.02, 0.02]]
    board = dict(
        reference=dict(xyz=points),
        targets=[dict(index=i, point_m=p) for i, p in enumerate(points)],
        visit_speeds=DEFAULTS["speeds"],
        visit_accelerations=DEFAULTS["accelerations"],
        point_distance_mm=-1,
    )
    steps = route(board, home, [0, 0, 0, 1])
    visits = [step for step in steps if step["phase"] == "position"]
    assert [step["index"] for step in visits] == [0, 1, 2, 3]
    for step, point in zip(visits, points, strict=True):
        assert step["tcp_m"] == pytest.approx([point[0], point[1], point[2] - 0.001])
    assert steps[-1]["phase"] == "return" and steps[-1]["tcp_m"] == home


def test_standalone_import_and_assets_do_not_load_station_or_dobot(tmp_path):
    program = """
import importlib.abc, sys
class Block(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, *args):
        if fullname.split('.')[0] in {
            'mmc_coin_battery_station', 'station_runtime',
            'dobot_control', 'piper_control', 'nero_control'
        }:
            raise RuntimeError('reverse/optional dependency: ' + fullname)
sys.meta_path.insert(0, Block())
from robot_calibration_ros.tcp_verification.sequence_backend import SequenceBackend
from robot_calibration_ros.tcp_verification.node import Rehearsal
from robot_calibration_ros.tcp_verification.session import Console
from robot_calibration_ros.tcp_verification.recipe import DEFAULTS
app = Console(Rehearsal(), 'portable_cell')
for path in ('/verify', '/verify.js', '/verify.css', '/views.js',
             '/calibration-assets/web/calibration_scene.js'):
    result = app.get(path)
    assert result[0] == 200 and result[1]
preview = app.backend.preview(DEFAULTS, None)
assert len(preview.public()['points']) == 20
app.close()
"""
    subprocess.run([sys.executable, "-c", program], cwd=tmp_path, check=True)
