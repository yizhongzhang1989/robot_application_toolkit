import os
import shutil
import socket
import subprocess
import time

import pytest
import redis


@pytest.fixture
def redis_server(tmp_path):
    executable = os.getenv("ROBOT_TEST_REDIS_SERVER") or shutil.which("redis-server")
    if not executable:
        pytest.skip("Set ROBOT_TEST_REDIS_SERVER for native Redis integration tests")
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    processes = []

    def start():
        process = subprocess.Popen(
            [
                executable,
                "--bind",
                "127.0.0.1",
                "--port",
                str(port),
                "--save",
                "",
                "--appendonly",
                "no",
                "--dir",
                str(tmp_path),
            ],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.STDOUT,
        )
        processes.append(process)
        client = redis.Redis(host="127.0.0.1", port=port, socket_timeout=0.2)
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            try:
                if client.ping():
                    return process
            except redis.RedisError:
                time.sleep(0.02)
            if process.poll() is not None:
                raise RuntimeError("Native Redis exited before ready")
        raise RuntimeError("Native Redis startup timed out")

    process = start()
    try:
        yield port, process, start
    finally:
        for process in processes:
            if process.poll() is None:
                process.terminate()
                process.wait(timeout=5)
