"""Explicit file-backed equipment/calibration configuration, independent of any station repo."""

import json
import re
from pathlib import Path

from robot_runtime_common.calibration_catalog import CalibrationCatalog, identifier
from robot_runtime_common.tcp_catalog import TcpCatalog

from .recipe import DEFAULTS, recipe


class FileSource:
    def __init__(self, config, *, base):
        if config.get("schema_version") != 1:
            raise ValueError("Unsupported TCP verification configuration schema")
        self.config = config
        self.station = identifier(config["station_id"])
        self.base = Path(base).resolve()
        self.root = self.path(config["data_dir"])
        self.toolkit = self.path(config["camera_toolkit_root"])
        self.catalog = CalibrationCatalog(self.path(config["calibration_dir"]), self.station)
        self.tools = TcpCatalog(self.path(config["tcp_catalog"]), self.station)
        self.bindings_file = self.path(config["bindings_file"])
        self.defaults = recipe(dict(DEFAULTS, **config.get("defaults", {})))

    @classmethod
    def load(cls, path):
        path = Path(path).resolve()
        content = path.read_bytes()
        source = cls(json.loads(content), base=path.parent)
        source.config_file = path
        source.config_bytes = content
        return source

    def path(self, value):
        return (self.base / value).resolve()

    def bindings(self):
        data = json.loads(self.bindings_file.read_text())
        if data.get("station_id") != self.station or data.get("mode") != "hardware":
            raise ValueError("Controller binding identity/mode mismatch")
        bindings = data.get("controllers", data.get("m1_point_controllers"))
        if (
            not isinstance(bindings, dict)
            or not bindings
            or not all(
                isinstance(ns, str) and re.fullmatch(r"(/[A-Za-z_][A-Za-z0-9_]*)+", ns)
                for ns in bindings.values()
            )
        ):
            raise ValueError("Invalid explicitly bound controller namespaces")
        for key in bindings:
            identifier(key)
        if len(set(bindings.values())) != len(bindings):
            raise ValueError("A controller can bind to only one robot")
        return bindings.copy()

    def calibration(self, args):
        from .acquisition import calibration

        return calibration(self.catalog, self.tools, args)

    def watch_paths(self):
        paths = (self.catalog.pointer, self.tools.path, self.bindings_file)
        if hasattr(self, "config_file"):
            if self.config_file.read_bytes() != self.config_bytes:
                raise ValueError("Verification configuration changed; restart the idle node")
            paths += (self.config_file,)
        return paths

    def overview(self):
        from industry_cv import USBCamera, USBCameraConfig

        return USBCamera(USBCameraConfig(**self.config["overview"]))

    def viewer_options(self):
        assets = {}
        for key, value in self.config.get("assets", {}).items():
            assets[identifier(key)] = {
                k: self.path(v) if k in {"model", "vendor"} else v for k, v in value.items()
            }
        return dict(
            station_id=self.station,
            mode="hardware",
            toolkit_root=self.toolkit,
            data_dir=self.root / "verification-view" / self.station,
            assets=assets,
        )
