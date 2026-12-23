"""Shared persistent acquisition records; no camera, robot or ROS initialization."""

import copy
import json
import re
import threading
import time
from pathlib import Path

ID = re.compile(r"[A-Za-z0-9_-]{1,80}\Z")


def atomic_json(path, value):
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False))
    temporary.replace(path)


def safe_child(root, name):
    root = Path(root).resolve()
    candidate = (root / name).resolve()
    if not candidate.is_relative_to(root) or candidate == root:
        raise ValueError("path must stay inside the selected artifact directory")
    return candidate


class CaptureSessions:
    """Versioned site-local records with atomic writes and cached summaries."""

    def __init__(self, root, mode):
        if mode not in {"sim", "hardware"}:
            raise ValueError("explicit acquisition mode required")
        self.root = Path(root).resolve() / mode
        self.mode = mode
        self.lock = threading.RLock()
        self._summaries = {}

    def directory(self, identity):
        if not isinstance(identity, str) or not ID.fullmatch(identity):
            raise ValueError("invalid session identity")
        return safe_child(self.root, identity)

    def read(self, identity):
        with self.lock:
            value = json.loads((self.directory(identity) / "session.json").read_text())
            if value["schema_version"] != 1 or value["acquisition_mode"] != self.mode:
                raise ValueError("session format or acquisition mode mismatch")
            return value

    def list(self):
        result = []
        for path in sorted(self.root.glob("*/session.json"), reverse=True):
            try:
                # A dashboard must not parse every historical image observation on
                # every refresh. Atomic replacement (including external writers)
                # changes this signature; failed reads never reuse a stale summary.
                with self.lock:
                    stat = path.stat()
                    signature = (stat.st_ino, stat.st_mtime_ns, stat.st_size)
                    cached = self._summaries.get(path)
                    if cached is None or cached[0] != signature:
                        value = self.read(path.parent.name)
                        # Historical events contain complete replay plans and feedback.
                        # Returning them in every session menu made JSON/copy work block
                        # the process's live feedback threads as failed runs accumulated.
                        summary = {k: v for k, v in value.items() if k not in {"samples", "events"}}
                        summary["event_count"] = len(value.get("events", []))
                        cached = (signature, summary)
                        self._summaries[path] = cached
                    result.append(copy.deepcopy(cached[1]))
            except (OSError, ValueError, KeyError):
                # Broken records remain on disk; they do not become selectable sessions.
                self._summaries.pop(path, None)
                continue
        return result

    def event(self, identity, kind, details):
        with self.lock:
            value = self.read(identity)
            value["events"].append(dict(time_unix=time.time(), kind=kind, details=details))
            atomic_json(self.directory(identity) / "session.json", value)
