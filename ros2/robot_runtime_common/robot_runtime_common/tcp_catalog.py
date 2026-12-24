"""Station-owned TCP definitions and provenance; no robot connection on import/load."""

import copy
import fcntl
import hashlib
import json
import os
import re
import tempfile
from pathlib import Path


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, allow_nan=False).encode()).hexdigest()


class TcpCatalog:
    def __init__(self, path, station_id):
        self.path, self.station_id = Path(path), station_id

    def read(self):
        if not self.path.exists():
            return dict(
                schema_version=1, station_id=self.station_id, revision=0, sim={}, hardware={}
            )
        value = json.loads(self.path.read_text())
        if (
            value.get("schema_version") != 1
            or value.get("station_id") != self.station_id
            or type(value.get("revision")) is not int
            or value["revision"] < 0
            or any(not isinstance(value.get(mode), dict) for mode in ("sim", "hardware"))
        ):
            raise ValueError("Invalid station TCP catalog identity/schema")
        return value

    def configuration(self, robot_id, mode, *, active=None):
        from robot_application_toolkit.tcp_configuration import TcpConfiguration

        robot = self.read()[mode].get(robot_id)
        if robot is None:
            if active not in (None, "flange"):
                raise ValueError(f"TCP {active!r} is not defined for {robot_id} in {mode}")
            return {"active": "flange", "definitions": {}}
        definitions = {name: entry["definition"] for name, entry in robot["entries"].items()}
        return TcpConfiguration(
            robot["mount_frame"],
            dict(
                mount_frame=robot["mount_frame"],
                definitions=definitions,
                active=active if active is not None else robot.get("active", "flange"),
            ),
        ).snapshot()

    def entry(self, robot_id, mode, name):
        try:
            return copy.deepcopy(self.read()[mode][robot_id]["entries"][name])
        except KeyError as exc:
            raise ValueError("TCP is not registered for this robot/mode") from exc

    def save(self, robot_id, mode, name, entry, *, mount_frame, revision, default=False):
        from robot_application_toolkit.tcp_configuration import TcpConfiguration

        if mode not in {"sim", "hardware"} or not re.fullmatch(r"[A-Za-z][A-Za-z0-9_]*", robot_id):
            raise ValueError("Invalid robot or mode")
        if name == "flange":
            raise ValueError("flange is reserved")
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with self.path.with_suffix(".lock").open("a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            value = self.read()
            if type(revision) is not int or value["revision"] != revision:
                raise ValueError("TCP catalog changed; refresh before saving")
            robot = value[mode].setdefault(
                robot_id, dict(mount_frame=mount_frame, active="flange", entries={})
            )
            if robot["mount_frame"] != mount_frame:
                raise ValueError("Robot mounting frame changed; review its TCP definitions")
            robot["entries"][name] = copy.deepcopy(entry)
            if default:
                robot["active"] = name
            TcpConfiguration(
                mount_frame,
                dict(
                    active=robot["active"],
                    definitions={key: item["definition"] for key, item in robot["entries"].items()},
                ),
            )
            value["revision"] += 1
            descriptor, temporary = tempfile.mkstemp(dir=self.path.parent, prefix=".tcp-")
            try:
                with os.fdopen(descriptor, "w") as stream:
                    json.dump(value, stream, indent=2, ensure_ascii=False, allow_nan=False)
                    stream.write("\n")
                    stream.flush()
                    os.fsync(stream.fileno())
                os.replace(temporary, self.path)
            finally:
                if os.path.exists(temporary):
                    os.unlink(temporary)
            return value
