"""Execution plug-in boundary: the dashboard does not know robot joint count or SDK."""

from importlib.metadata import entry_points
from typing import Protocol

from .recipe import Preview


class Backend(Protocol):
    mode: str
    defaults: dict

    def active(self) -> dict | None: ...
    def preview(self, data: dict, job) -> Preview: ...
    def execute(self, data: dict, preview: Preview, job) -> dict: ...
    def viewer(self, node): ...
    def inspect_rates(self, robot: str) -> dict: ...
    def acknowledge(self, data: dict, sha: str, job) -> None: ...


def load_backend(name, source):
    if name == "moveit_sequence":
        from .sequence_backend import SequenceBackend

        return SequenceBackend(source)
    if name == "m1pro":
        from .adapters.m1.backend import M1Backend

        return M1Backend(source)
    matches = list(entry_points(group="robot_calibration_ros.tcp_verification", name=name))
    if len(matches) != 1:
        raise ValueError(f"No unique installed TCP verification adapter: {name}")
    backend = matches[0].load()(source)
    if backend.mode != "hardware":
        raise ValueError("Hardware selection requires a hardware execution adapter")
    return backend
