"""Bounded asynchronous feedback mirror; Redis stalls never block ROS callbacks."""

import copy
import threading
import time

from .parameters import backend_from
from .redis_backend import StoreError


class StateMirror:
    def __init__(self, backend, namespace, *, ttl_s=2.0, timeout_s=0.5):
        self.backend, self.namespace, self.ttl_s = backend, namespace, ttl_s
        self.timeout_s = timeout_s
        self.error = None
        self._condition = threading.Condition()
        self._pending = None
        self._closed = False
        backend.ping()
        self._thread = threading.Thread(target=self._run, name="redis-state-mirror", daemon=True)
        self._thread.start()

    def publish(self, value):
        with self._condition:
            if self._closed:
                return
            self._pending = (copy.deepcopy(value), time.time(), time.monotonic())
            self._condition.notify()

    def _run(self):
        while True:
            with self._condition:
                self._condition.wait_for(lambda: self._pending is not None or self._closed)
                if self._closed:
                    return
                value, stamp, received = self._pending
                self._pending = None
            remaining = self.ttl_s - (time.monotonic() - received)
            if remaining <= 0:
                continue
            try:
                self.backend.set_status(
                    self.namespace, "state", value, ttl_s=remaining, timestamp=stamp
                )
                self.error = None
            except (StoreError, ValueError):
                # Drop the old sample; a later fresh sample can recover the channel.
                self.error = "Redis state mirror unavailable"

    def close(self):
        with self._condition:
            self._closed = True
            self._condition.notify_all()
        self._thread.join(timeout=self.timeout_s + 1)
        self.backend.close()


def create_mirror(node, config, *, ttl_s=2.0):
    if config.connection["state_store"] != "redis":
        return None
    return StateMirror(
        backend_from(config.connection),
        "feedback" + node.get_fully_qualified_name(),
        ttl_s=ttl_s,
        timeout_s=config.connection["redis_timeout_s"],
    )
