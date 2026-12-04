import json

import pytest
from robot_runtime_common import ConfigError, ConfigManager
from robot_runtime_common.parameters import ParameterSpec


def test_independent_managers_env_paths_and_failed_reload(tmp_path):
    first = tmp_path / "a.yaml"
    first.write_text("shared: {host: '${CAM_HOST}'}\nrobots: {arm: {paths: {model: model.urdf}}}\n")
    second = tmp_path / "b.json"
    second.write_text(json.dumps({"robots": [{"id": "other"}]}))
    a = ConfigManager(first, environ={"CAM_HOST": "camera.local"})
    b = ConfigManager(second)
    assert a.get("shared.host") == "camera.local"
    assert a.get_robot("arm").get("paths.model") == str(tmp_path / "model.urdf")
    assert b.list_robots() == ["other"]
    assert b.get_robot("other").get("id") == "other"
    first.write_text("shared: '${UNSET}'")
    with pytest.raises(ConfigError, match="UNSET"):
        a.reload()
    assert a.get("shared.host") == "camera.local"
    copy = a.get_all()
    copy["shared"]["host"] = "changed"
    assert a.get("shared.host") == "camera.local"


def test_native_ros_and_explicit_selector(tmp_path):
    path = tmp_path / "runtime.yaml"
    path.write_text("""shared:
  parameters: {fps: 25.0, quality: 75}
nodes:
  /cell/camera: {fps: 10.0}
/**:
  ros__parameters: {quality: 80}
/cell/camera:
  ros__parameters: {fps: 12.0}
services:
  camera: {ros__parameters: {fps: 5.0}}
""")
    config = ConfigManager(path)
    assert config.node_parameters("/cell/camera") == {"fps": 12.0, "quality": 80}
    assert config.node_parameters("/cell/camera", key="services.camera") == {
        "fps": 5.0,
        "quality": 75,
    }
    with pytest.raises(ConfigError, match="Unknown configuration section"):
        config.node_parameters("/cell/camera", key="services.missing")


def test_explicit_config_required_and_legacy_robots(tmp_path, monkeypatch):
    monkeypatch.delenv("ROBOT_CONFIG_FILE", raising=False)
    with pytest.raises(ConfigError, match="Specify"):
        ConfigManager()
    path = tmp_path / "robots.yaml"
    path.write_text("version: 1\nshared: {}\narm_1: {network: {namespace: /arm_1}}\n")
    manager = ConfigManager(path)
    assert manager.list_robots() == ["arm_1"]
    assert manager.get_robot("arm_1").has("network.namespace")
    assert not manager.get_robot("arm_1").has("missing")


def test_selected_node_ignores_environment_of_unselected_devices_and_exports_native_ros(tmp_path):
    from robot_runtime_common.cli import native_parameters

    path = tmp_path / "runtime.yaml"
    path.write_text("""robots:
  unused: {arguments: ['${UNSET_DRIVER_ADDRESS}']}
nodes:
  /spacenav: {full_scale: 350.0, zero_when_static: true}
  /missing_camera: {camera_ip: '${UNSET_CAMERA_ADDRESS}'}
""")
    manager = ConfigManager(path, expand_environment=False)
    assert manager.get_robot("unused").get("arguments") == ["${UNSET_DRIVER_ADDRESS}"]
    assert native_parameters(path, "/spacenav") == {"full_scale": 350.0, "zero_when_static": True}
    with pytest.raises(ConfigError, match="UNSET_CAMERA_ADDRESS"):
        native_parameters(path, "/missing_camera")


@pytest.mark.parametrize("value", [True, float("nan"), float("inf"), -1.0, 100.0, "5"])
def test_parameter_validation_rejects_bad_rates(value):
    with pytest.raises(ConfigError):
        ParameterSpec(5.0, minimum=0.1, maximum=60).checked("rate", value)
