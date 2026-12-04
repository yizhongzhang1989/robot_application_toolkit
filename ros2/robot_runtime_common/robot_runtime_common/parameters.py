"""ROS parameter declarations with one precedence and persistence contract.

Defaults < saved mutable parameters < shared/node config < ROS overrides.
The optional store has load()/save(mapping); imports here never connect to Redis.
Only accepted, allowlisted values are saved, after rclpy commits the transaction.
"""

import json
import math
import os
from dataclasses import dataclass

from .config import ConfigError, ConfigManager


@dataclass(frozen=True)
class ParameterSpec:
    default: object
    mutable: bool = False
    persist: bool = False
    minimum: float | None = None
    maximum: float | None = None
    choices: tuple = ()
    description: str = ""

    def checked(self, name, value):
        expected = type(self.default)
        if expected is float and type(value) is int:
            value = float(value)
        if type(value) is not expected:
            raise ConfigError(f"{name}: expected {expected.__name__}")
        if isinstance(value, (int, float)) and not isinstance(value, bool):
            if not math.isfinite(value):
                raise ConfigError(f"{name}: must be finite")
            if self.minimum is not None and value < self.minimum:
                raise ConfigError(f"{name}: below minimum")
            if self.maximum is not None and value > self.maximum:
                raise ConfigError(f"{name}: above maximum")
        if self.choices and value not in self.choices:
            raise ConfigError(f"{name}: unsupported value")
        return value


def bootstrap_parameter(node, name, default):
    from rcl_interfaces.msg import ParameterDescriptor

    if not node.has_parameter(name):
        node.declare_parameter(name, default, ParameterDescriptor(read_only=True))
    return node.get_parameter(name).value


class NodeConfig:
    def __init__(self, node, specs, *, store=None, config_file=None, config_key=""):
        from rcl_interfaces.msg import ParameterDescriptor

        self.node, self.specs, self.store = node, dict(specs), store
        filename = bootstrap_parameter(
            node, "config_file", config_file or os.getenv("ROBOT_CONFIG_FILE", "")
        )
        key = bootstrap_parameter(node, "config_key", config_key)
        root = bootstrap_parameter(node, "config_root", "")
        supplied_defaults = json.loads(bootstrap_parameter(node, "config_defaults", "{}"))
        if not isinstance(supplied_defaults, dict):
            raise ConfigError("config_defaults must encode a parameter mapping")
        self.manager = (
            ConfigManager(filename, root=root or None, expand_environment=False)
            if filename
            else None
        )
        configured = (
            self.manager.node_parameters(node.get_fully_qualified_name(), key=key)
            if self.manager
            else {}
        )
        saved = store.load() if store else {}
        for name, spec in self.specs.items():
            if spec.persist and not spec.mutable:
                raise ConfigError(f"{name}: only mutable parameters may be auto-restored")
            default = supplied_defaults.get(name, spec.default)
            default = saved.get(name, default) if spec.persist else default
            default = spec.checked(name, configured.get(name, default))
            node.declare_parameter(
                name,
                default,
                ParameterDescriptor(read_only=not spec.mutable, description=spec.description),
            )
            spec.checked(name, node.get_parameter(name).value)
        self._last_saved = None
        self._closed = False
        self.last_store_error = None
        node.add_on_set_parameters_callback(self._validate)
        self._timer = node.create_timer(0.5, self.save) if store else None

    def _validate(self, parameters):
        from rcl_interfaces.msg import SetParametersResult

        try:
            for parameter in parameters:
                if parameter.name in self.specs:
                    spec = self.specs[parameter.name]
                    if not spec.mutable:
                        raise ConfigError(f"{parameter.name}: restart required")
                    spec.checked(parameter.name, parameter.value)
        except ConfigError as exc:
            return SetParametersResult(successful=False, reason=str(exc))
        return SetParametersResult(successful=True)

    def __getitem__(self, name):
        return self.node.get_parameter(name).value

    def values(self):
        return {name: self[name] for name in self.specs}

    def save(self):
        if self.store is None or self._closed:
            return
        values = {name: self[name] for name, spec in self.specs.items() if spec.persist}
        if values == self._last_saved:
            return
        try:
            self.store.save(values)
        except (OSError, RuntimeError) as exc:
            self.last_store_error = type(exc).__name__
            return
        self._last_saved = values
        self.last_store_error = None

    def close(self):
        if self._closed:
            return
        self.save()
        self._closed = True
        if self._timer is not None:
            self.node.destroy_timer(self._timer)
            self._timer = None
        if self.store is not None and hasattr(self.store, "close"):
            self.store.close()
