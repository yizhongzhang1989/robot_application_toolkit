"""Portable calibration snapshots. Reading a published version needs no ROS or session archive."""

import fcntl
import hashlib
import json
import os
import re
import tempfile
import time
import uuid
from contextlib import contextmanager
from pathlib import Path

from .tcp_catalog import digest


def identifier(value):
    if not isinstance(value, str) or not re.fullmatch(r"[A-Za-z0-9_-]{1,80}", value):
        raise ValueError("无效的标定标识")
    return value


def setup_name(value):
    if identifier(value) in {"sim", "versions"}:
        raise ValueError("安装批次名称与参数库目录冲突")
    return value


def _encode(value):
    return (
        json.dumps(value, indent=2, sort_keys=True, ensure_ascii=False, allow_nan=False) + "\n"
    ).encode()


def _paths(data):
    for group in ("cameras", "robots", "boards"):
        for name, entry in sorted(data[group].items()):
            prefix = group + "/" + identifier(name)
            if group == "boards":
                yield prefix + ".json", entry
                continue
            allowed = {"intrinsics", "extrinsics"} if group == "cameras" else {"tcp", "base"}
            if not entry or not entry.keys() <= allowed:
                raise ValueError("未知参数文件")
            for kind, body in sorted(entry.items()):
                yield prefix + "/" + kind + ".json", body


def _write(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("xb") as f:
        f.write(data)
        f.flush()
        os.fsync(f.fileno())


class CalibrationCatalog:
    """An immutable version tree and a single atomic, explicitly accepted pointer."""

    def __init__(self, root, station_id, mode="hardware"):
        if mode not in {"hardware", "sim"}:
            raise ValueError("无效的标定模式")
        root = Path(root).resolve()
        self.root = root if mode == "hardware" else root / "sim"
        self.identity = dict(schema_version=1, station_id=identifier(station_id), mode=mode)
        self.pointer = self.root / "active.json"

    @contextmanager
    def _locked(self):
        self.root.mkdir(parents=True, exist_ok=True)
        with (self.root / ".catalog.lock").open("a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            yield

    def _replace_pointer(self, value):
        tmp = self.root / (".active-" + uuid.uuid4().hex)
        try:
            _write(tmp, _encode(value))
            os.replace(tmp, self.pointer)
        finally:
            tmp.unlink(missing_ok=True)

    def status(self):
        if not self.pointer.exists():
            return dict(self.identity, revision=0, active=None)
        state = json.loads(self.pointer.read_text())
        if (
            any(state.get(k) != v for k, v in self.identity.items())
            or type(state.get("revision")) is not int
            or state["revision"] < 0
            or "active" not in state
        ):
            raise ValueError("生效标定的工位、模式或版本不匹配")
        return state

    def _directory(self, setup, version):
        if not re.fullmatch(r"v_[0-9a-f]{20}", identifier(version)):
            raise ValueError("标定版本无效")
        directory = self.root / "versions" / setup_name(setup) / version
        if directory.resolve() != directory:
            raise ValueError("标定版本目录不能重定向")
        return directory

    def describe(self, setup, data):
        files = {name: hashlib.sha256(_encode(value)).hexdigest() for name, value in _paths(data)}
        if not files:
            raise ValueError("请至少选择一项标定结果")
        manifest = dict(
            self.identity,
            setup_id=setup_name(setup),
            units="m",
            files=files,
            cameras=sorted(data["cameras"]),
            robots=sorted(data["robots"]),
            boards=sorted(data["boards"]),
        )
        return dict(manifest, version="v_" + digest(manifest)[:20])

    def save(self, setup, data, expected_version):
        manifest = self.describe(setup, data)
        if expected_version != manifest["version"]:
            raise ValueError("标定来源已变化，请重新预览")
        directory = self._directory(setup, expected_version)
        with self._locked():
            status = self.status()
            alias = self.root / setup
            if alias.exists() and not alias.is_symlink():
                raise ValueError("批次路径已存在，拒绝覆盖")
            if not directory.exists():
                directory.parent.mkdir(parents=True, exist_ok=True)
                with tempfile.TemporaryDirectory(dir=directory.parent, prefix=".draft-") as tmp:
                    for path, value in _paths(data):
                        _write(Path(tmp) / path, _encode(value))
                    _write(
                        Path(tmp) / "manifest.json",
                        _encode(dict(manifest, created_unix=time.time())),
                    )
                    os.rename(tmp, directory)
            snapshot = self.read(setup, expected_version)
            if not self.pointer.exists():
                self._replace_pointer(status)
            # The convenient setup path shows the last saved snapshot. Readers of
            # accepted data always follow active.json directly to an immutable version.
            link = self.root / (".latest-" + uuid.uuid4().hex)
            try:
                link.symlink_to(directory.relative_to(self.root), target_is_directory=True)
                os.replace(link, alias)
            finally:
                link.unlink(missing_ok=True)
            return snapshot

    def read(self, setup, version):
        directory = self._directory(setup, version)
        path = directory / "manifest.json"
        if path.is_symlink():
            raise ValueError("标定清单不能重定向")
        manifest = json.loads(path.read_text())
        data = dict(cameras={}, robots={}, boards={})
        for path, checksum in manifest["files"].items():
            if not re.fullmatch(
                r"(?:(?:cameras|robots)/[\w-]+/(?:intrinsics|extrinsics|base|tcp)|boards/[\w-]+)\.json",
                path,
            ):
                raise ValueError("标定文件路径无效")
            file = directory / path
            if file.resolve() != file:
                raise ValueError("标定文件不能重定向")
            raw = file.read_bytes()
            if hashlib.sha256(raw).hexdigest() != checksum:
                raise ValueError("标定文件校验失败：" + path)
            group, name, *kind = path[:-5].split("/")
            if group == "boards":
                data[group][name] = json.loads(raw)
            else:
                data[group].setdefault(name, {})[kind[0]] = json.loads(raw)
        expected = self.describe(setup, data)
        if expected["version"] != version or expected != {
            k: v for k, v in manifest.items() if k != "created_unix"
        }:
            raise ValueError("标定清单与版本不一致")
        return dict(manifest=manifest, **data)

    def versions(self):
        entries = []
        for path in (self.root / "versions").glob("*/v_*/manifest.json"):
            setup, version = path.parent.parent.name, path.parent.name
            try:
                entries.append(self.read(setup, version)["manifest"])
            except (OSError, KeyError, ValueError, TypeError):
                # An invalid snapshot must not prevent rollback to an intact one.
                entries.append(dict(setup_id=setup, version=version, invalid=True, created_unix=0))
        return sorted(entries, key=lambda v: v["created_unix"], reverse=True)

    def activate(self, setup, version, *, revision, confirmed, note):
        if confirmed is not True or not isinstance(note, str) or not 1 <= len(note.strip()) <= 256:
            raise ValueError("请确认验收并填写验收依据")
        with self._locked():
            previous = self.status()
            if type(revision) is not int or revision != previous["revision"]:
                raise ValueError("生效版本已变化，请刷新后再确认")
            manifest = self.read(setup, version)["manifest"]
            active = dict(
                setup_id=setup,
                version=version,
                manifest_sha256=digest(manifest),
                accepted_by_operator=True,
                accepted_unix=time.time(),
                note=note.strip(),
            )
            status = dict(self.identity, revision=revision + 1, active=active)
            self._replace_pointer(status)
            return status

    def read_active(self):
        state = self.status()
        active = state["active"]
        if active is None:
            return None
        snapshot = self.read(active["setup_id"], active["version"])
        if active.get("accepted_by_operator") is not True or digest(
            snapshot["manifest"]
        ) != active.get("manifest_sha256"):
            raise ValueError("生效参数未确认或标定清单校验失败")
        return dict(snapshot, activation=state)
