"""Atomic snapshots of explicitly persistent values, retaining original timestamps."""

import json
import os
import tempfile
from pathlib import Path


class SnapshotFile:
    def __init__(self, backend, path):
        self.backend = backend
        self.path = Path(path).expanduser().resolve()
        self._last = None

    def restore(self):
        if not self.path.exists():
            return self.backend.restore_snapshot({})
        if self.path.stat().st_size > 64 * 1024 * 1024:
            raise ValueError("Snapshot exceeds 64 MiB limit")
        saved = json.loads(self.path.read_text(encoding="utf-8"))
        if saved.get("schema_version") != 1 or saved.get("prefix") != self.backend.key_prefix:
            raise ValueError("Snapshot schema or prefix does not match")
        return self.backend.restore_snapshot(saved["entries"])

    def save(self):
        entries = self.backend.persistent_snapshot()
        if entries == self._last:
            return False
        self.path.parent.mkdir(parents=True, exist_ok=True)
        content = json.dumps(
            {"schema_version": 1, "prefix": self.backend.key_prefix, "entries": entries},
            ensure_ascii=False,
            allow_nan=False,
        )
        if len(content.encode("utf-8")) > 64 * 1024 * 1024:
            raise ValueError("Snapshot exceeds 64 MiB limit")
        fd, temporary = tempfile.mkstemp(prefix=".status-", dir=self.path.parent)
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as stream:
                stream.write(content)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, self.path)
            directory = os.open(self.path.parent, os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(directory)
            finally:
                os.close(directory)
        finally:
            if os.path.exists(temporary):
                os.unlink(temporary)
        self._last = entries
        return True
