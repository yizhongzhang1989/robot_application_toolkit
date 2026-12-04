import json
import multiprocessing
import time
import urllib.request

import numpy as np
import pytest
from robot_status_redis import RedisBackend, RobotStatusClient, StoreError, codec
from robot_status_redis.mirror import StateMirror
from robot_status_redis.persistence import SnapshotFile
from robot_status_redis.web import StatusWeb


def _writer(port, prefix):
    client = RobotStatusClient(port=port, key_prefix=prefix)
    client.set_status("arm", "pose", {"x": 1.0}, ttl_s=5)
    client.shutdown()


def test_cross_process_notification_and_client_isolation(redis_server):
    port, _, _ = redis_server
    a = RedisBackend(port=port, key_prefix="cell:a")
    b = RedisBackend(port=port, key_prefix="cell:b")
    try:
        with a.events() as events:
            child = multiprocessing.get_context("spawn").Process(
                target=_writer, args=(port, "cell:a")
            )
            child.start()
            child.join(timeout=5)
            assert child.exitcode == 0
            event = events.get_message(timeout=2)
            assert json.loads(event["data"])["operation"] == "set"
        assert a.get_status("arm", "pose") == {"x": 1.0}
        assert b.get_status("arm", "pose") is None
        a.set_status("a:b", "c", 1)
        a.set_status("a", "b:c", 2)
        a.set_status("中文*", "x:y", 3)
        assert a.get_status("a:b", "c") == 1
        assert a.get_status("a", "b:c") == 2
        assert set(a.list_status("中文*")) == {"中文*"}
    finally:
        a.close()
        b.close()


def test_snapshot_restart_and_deletion_do_not_restore_feedback(redis_server, tmp_path):
    port, process, restart = redis_server
    backend = RedisBackend(port=port, key_prefix="restore")
    snapshot = SnapshotFile(backend, tmp_path / "settings.json")
    snapshot.restore()
    backend.set_status("parameters/camera", "rate", 12.0, persistent=True)
    timestamp = backend.get_entry("parameters/camera", "rate")["timestamp"]
    backend.set_status("arm", "feedback", {"connected": True}, ttl_s=0.05)
    snapshot.save()
    backend.redis.set("unrelated", "keep")
    assert SnapshotFile(backend, snapshot.path).restore() == 0
    assert backend.redis.get("unrelated") == "keep"
    time.sleep(0.07)
    assert backend.get_entry("arm", "feedback") is None
    process.terminate()
    process.wait(timeout=5)
    process = restart()
    assert SnapshotFile(backend, snapshot.path).restore() == 1
    assert backend.get_status("arm", "feedback") is None
    assert backend.get_entry("parameters/camera", "rate")["timestamp"] == timestamp
    backend.delete_status("parameters/camera", "rate")
    # Even before disk save, restarting only the service must not resurrect a deletion.
    assert SnapshotFile(backend, snapshot.path).restore() == 0
    assert backend.get_status("parameters/camera", "rate") is None
    snapshot.save()
    process.terminate()
    process.wait(timeout=5)
    restart()
    assert SnapshotFile(backend, snapshot.path).restore() == 0
    assert backend.get_status("parameters/camera", "rate") is None
    assert snapshot.path.stat().st_mode & 0o777 == 0o600
    backend.close()


def test_safe_codec_and_explicit_errors(redis_server):
    port, process, _ = redis_server
    backend = RedisBackend(port=port)
    matrix = np.arange(6, dtype=np.float64).reshape(2, 3)
    backend.set_status("vision", "matrix", matrix)
    np.testing.assert_array_equal(backend.get_status("vision", "matrix"), matrix)
    values = {"tuple": (1, 2), "set": {"a", "b"}, "bytes": b"\x00\x01", "$type": "evil"}
    backend.set_status("vision", "types", values)
    assert backend.get_status("vision", "types") == values
    for bad in [object(), np.array([object()]), float("nan")]:
        with pytest.raises(ValueError):
            backend.set_status("vision", "bad", bad)
    with pytest.raises(ValueError):
        codec.decode({"$type": "ndarray", "dtype": "O", "shape": [1], "data": ""})
    backend.redis.set(backend._key("bad", "pickle"), '{"pickle":"untrusted"}')
    with pytest.raises(StoreError):
        backend.get_status("bad", "pickle")
    process.terminate()
    process.wait(timeout=5)
    with pytest.raises(StoreError):
        backend.get_status("missing", "missing")
    backend.close()


def test_web_query_and_delete_share_the_python_store(redis_server):
    port, _, _ = redis_server
    backend = RedisBackend(port=port, key_prefix="web-test")
    backend.set_status("settings/camera", "rate", 10, persistent=True)
    web = StatusWeb(backend, port=0)
    root = "http://127.0.0.1:" + str(web.server.server_port)
    try:
        with urllib.request.urlopen(root + "/api/status/settings%2Fcamera", timeout=2) as response:
            data = json.load(response)
        assert data["status"]["settings/camera"]["rate"]["value"] == 10
        request = urllib.request.Request(
            root + "/api/status/settings%2Fcamera/rate", method="DELETE"
        )
        with urllib.request.urlopen(request, timeout=2) as response:
            assert json.load(response)["deleted"]
        assert backend.get_entry("settings/camera", "rate") is None
        assert backend.persistent_snapshot() == {}
    finally:
        web.close()
        backend.close()


def test_feedback_mirror_expires_without_persisting_or_blocking_producer(redis_server):
    port, _, _ = redis_server
    writer = RedisBackend(port=port, key_prefix="mirror")
    reader = RedisBackend(port=port, key_prefix="mirror")
    mirror = StateMirror(writer, "feedback/test", ttl_s=0.15)
    try:
        before = time.time()
        mirror.publish({"connected": True})
        deadline = time.monotonic() + 2
        while reader.get_entry("feedback/test", "state") is None:
            assert time.monotonic() < deadline
            time.sleep(0.005)
        entry = reader.get_entry("feedback/test", "state")
        assert before <= entry["timestamp"] <= time.time()
        assert not entry["persistent"] and reader.persistent_snapshot() == {}
        time.sleep(0.2)
        assert reader.get_entry("feedback/test", "state") is None
    finally:
        mirror.close()
        reader.close()
