"""File-driven plant used only by the isolated controller_manager tests."""

import json
import time
from pathlib import Path


class Backend:
    def __init__(self, config):
        self.directory = Path(config["directory"])
        self.enabled = False

    def record(self, operation):
        with (self.directory / "operations").open("a") as stream:
            stream.write(operation + "\n")

    def read(self):
        state = json.loads((self.directory / "feedback.json").read_text())
        return dict(state, enabled=self.enabled, command_ready=self.enabled)

    def enable(self, enabled):
        self.record("enable")
        time.sleep(self.read().get("enable_delay", 0.0))
        self.enabled = enabled

    def idle(self):
        with (self.directory / "output-times").open("a") as stream:
            stream.write(str(time.monotonic()) + "\n")

    def command(self, target):
        self.record("command")

    def stop(self):
        self.record("stop")

    def close(self):
        self.record("close")
