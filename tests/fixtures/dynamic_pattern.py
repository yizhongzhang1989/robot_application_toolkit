"""Registered only in a temporary toolkit registry; no copied detector or renderer."""

import json
import time
from pathlib import Path

import numpy as np

from .base import CalibrationPattern
from .grid_board import GridBoard
from .standard_chessboard import StandardChessboard


class IsolatedPanel(CalibrationPattern):
    PATTERN_INFO = dict(id="isolated_coded_panel", category="test", icon="T")

    @classmethod
    def get_configuration_schema(cls):
        return json.loads(Path(__file__).with_suffix(".json").read_text())

    def __init__(self, parameters):
        super().__init__("isolated_coded_panel", "Isolated coded panel", "Isolated test")
        fields = self.get_configuration_schema()["parameters"]
        self.values = {**{f["name"]: f["default"] for f in fields}, **parameters}
        self.native = GridBoard(
            **{f["native_name"]: self.values[f["name"]] for f in fields if "native_name" in f}
        )

    @classmethod
    def from_json(cls, data):
        return cls(data["parameters"])

    def _get_parameters_dict(self):
        return self.values.copy()

    def detect_corners(self, image, **kwargs):
        return self.native.detect_corners(image, **kwargs)

    def generate_object_points(self, point_ids=None):
        return self.native.generate_object_points(point_ids)

    def draw_corners(self, image, corners, point_ids=None):
        return self.native.draw_corners(image, corners, point_ids)

    def generate_pattern_image(self, **kwargs):
        fault = self.values.get("fixture_fault")
        if fault == "memory":
            return np.ones((1024, 1024, 1024), dtype=np.uint8)
        if fault == "timeout":
            time.sleep(20)
        if fault == "oversize":
            return np.zeros((2401, 10), dtype=np.uint8)
        return self.native.generate_pattern_image(pixel_per_square=80, border_pixels=30)


class IsolatedOrderedPanel(IsolatedPanel):
    """A previously unknown ordered type, reusing the native chessboard unchanged."""

    PATTERN_INFO = dict(id="isolated_ordered_panel", category="test", icon="O")

    @classmethod
    def get_configuration_schema(cls):
        return StandardChessboard.get_configuration_schema()

    def __init__(self, parameters):
        CalibrationPattern.__init__(
            self, "isolated_ordered_panel", "Isolated ordered panel", "Isolated test"
        )
        self.native = StandardChessboard.from_json(dict(parameters=parameters))
        self.values = self.native.to_json()["parameters"]
