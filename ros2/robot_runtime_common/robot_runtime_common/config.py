"""Central YAML/JSON configuration without process-global singleton state."""

import copy
import os
import re
from collections.abc import Mapping
from pathlib import Path

import yaml


class ConfigError(ValueError):
    pass


_MISSING = object()
_VARIABLE = re.compile(r"\$\{([A-Za-z_][A-Za-z_0-9]*)\}")


def _lookup(data, key, default=None):
    for part in key.split(".") if key else []:
        if not isinstance(data, Mapping) or part not in data:
            return default
        data = data[part]
    return copy.deepcopy(data)


def merge(base, overlay):
    """Merge mappings recursively, replace lists/scalars, never mutate inputs."""
    result = copy.deepcopy(base)
    for key, value in overlay.items():
        result[key] = (
            merge(result[key], value)
            if isinstance(result.get(key), dict) and isinstance(value, dict)
            else copy.deepcopy(value)
        )
    return result


class RobotConfig:
    def __init__(self, name, data):
        self.name = name
        self._data = copy.deepcopy(data)

    def get(self, key, default=None):
        return _lookup(self._data, key, default)

    def has(self, key):
        return self.get(key, _MISSING) is not _MISSING

    def get_all(self):
        return copy.deepcopy(self._data)

    def __getitem__(self, key):
        return copy.deepcopy(self._data[key])


class ConfigManager(RobotConfig):
    """Resolve explicit files, ${ENV} and values in `paths` mappings.

    Relative paths are relative to config_root, or the configuration file's
    directory. No home-directory or current-working-directory search is done.
    Undefined environment variables fail; secrets are never included in errors.
    """

    def __init__(self, config_path=None, *, root=None, environ=None, expand_environment=True):
        selected = config_path or os.environ.get("ROBOT_CONFIG_FILE")
        if not selected:
            raise ConfigError("Specify config_file or ROBOT_CONFIG_FILE")
        self.path = Path(selected).expanduser().resolve()
        self.root = Path(root).expanduser().resolve() if root else self.path.parent
        self.environ = dict(os.environ if environ is None else environ)
        self.expand_environment = expand_environment
        self.reload()

    def reload(self):
        try:
            raw = yaml.safe_load(self.path.read_text(encoding="utf-8"))
        except (OSError, yaml.YAMLError) as exc:
            raise ConfigError("Cannot read valid YAML/JSON configuration") from exc
        if not isinstance(raw, dict):
            raise ConfigError("Configuration root must be a mapping")
        # Commit only after the entire new file passes validation.
        data = self._expand(raw, expand_environment=self.expand_environment)
        super().__init__("configuration", data)

    def _expand(self, value, *, paths=False, expand_environment=True):
        if isinstance(value, dict):
            if any(not isinstance(key, str) for key in value):
                raise ConfigError("Configuration keys must be strings")
            return {
                key: self._expand(
                    v, paths=paths or key == "paths", expand_environment=expand_environment
                )
                for key, v in value.items()
            }
        if isinstance(value, list):
            return [
                self._expand(v, paths=paths, expand_environment=expand_environment) for v in value
            ]
        if not isinstance(value, str):
            return value

        def substitute(match):
            key = match.group(1)
            if key not in self.environ:
                raise ConfigError(f"Missing environment variable {key}")
            return self.environ[key]

        if expand_environment:
            value = _VARIABLE.sub(substitute, value)
        if paths and value:
            path = Path(value).expanduser()
            value = str((self.root / path).resolve())
        return value

    def list_robots(self):
        robots = self._data.get("robots")
        if isinstance(robots, list):
            return [robot["id"] for robot in robots]
        if isinstance(robots, dict):
            return list(robots)
        return [
            key
            for key, value in self._data.items()
            if key not in {"version", "shared", "nodes", "services", "paths"}
            and isinstance(value, dict)
        ]

    def get_robot(self, robot_name):
        robots = self._data.get("robots", self._data)
        if isinstance(robots, list):
            robots = {robot["id"]: robot for robot in robots}
        if robot_name not in self.list_robots():
            raise ConfigError(f"Unknown robot: {robot_name}")
        return RobotConfig(robot_name, robots[robot_name])

    def node_parameters(self, name, *, key=""):
        """shared.parameters < selected node. ROS CLI overrides are applied by rclpy."""
        shared = self.get("shared.parameters", {})
        if key:
            selected = self.get(key, _MISSING)
            if selected is _MISSING:
                raise ConfigError(f"Unknown configuration section: {key}")
        else:
            selected = self.get("nodes", {}).get(name, {})
            # Also accept the native ROS parameter file schema.
            shared = merge(shared, self._data.get("/**", {}).get("ros__parameters", {}))
            selected = merge(selected, self._data.get(name, {}).get("ros__parameters", {}))
        if not isinstance(shared, dict) or not isinstance(selected, dict):
            raise ConfigError("Node parameters must be mappings")
        return self._expand(merge(shared, selected.get("ros__parameters", selected)))


def get_config(config_path=None, **kwargs):
    return ConfigManager(config_path, **kwargs)
