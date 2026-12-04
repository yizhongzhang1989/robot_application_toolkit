"""Transport-neutral exclusive control lease, enforced by a robot controller.

A tokenless legacy producer works only before acquisition or after explicit release.
Expiration latches the command gate until a new, explicit acquisition.
The controller must call take_expiration() in its control loop and hold the robot.
"""

import contextlib
import contextvars
import math
import secrets
import threading
import time

_TOKEN = contextvars.ContextVar("robot_control_token", default=None)


@contextlib.contextmanager
def control_scope(token):
    reset = _TOKEN.set(token)
    try:
        yield
    finally:
        _TOKEN.reset(reset)


class ControlLease:
    def __init__(self, lock=None, clock=time.monotonic):
        self._lock = lock or threading.RLock()
        self._clock = clock
        self._token = None
        self._owner = None
        self._deadline = 0.0
        self._latched = False
        self._stop_pending = False

    @staticmethod
    def _ttl(ttl):
        if type(ttl) not in (int, float) or not math.isfinite(ttl) or not 0.5 <= ttl <= 30:
            raise ValueError("lease ttl_s must be within 0.5..30 seconds")

    def _expire(self):
        if self._token and self._clock() >= self._deadline:
            self._token = self._owner = None
            self._latched = self._stop_pending = True

    def take_expiration(self):
        with self._lock:
            self._expire()
            pending, self._stop_pending = self._stop_pending, False
            return pending

    def acquire(self, owner, ttl_s):
        self._ttl(ttl_s)
        if not isinstance(owner, str) or not owner.strip() or len(owner) > 128:
            raise ValueError("control owner must contain 1..128 characters")
        with self._lock:
            self._expire()
            if self._token:
                raise RuntimeError("robot is owned by another control session")
            if self._stop_pending:
                raise RuntimeError("controller must confirm expiration hold before reacquisition")
            self._token, self._owner = secrets.token_urlsafe(32), owner
            self._deadline = self._clock() + ttl_s
            self._latched = False
            return {**self.snapshot(), "token": self._token}

    def require(self):
        with self._lock:
            self._expire()
            token = _TOKEN.get()
            if self._latched or (
                self._token and not secrets.compare_digest(token or "", self._token)
            ):
                raise RuntimeError("exclusive robot control is required")
            if token and not self._token:
                raise RuntimeError("control token is no longer valid")

    def renew(self, ttl_s):
        self._ttl(ttl_s)
        with self._lock:
            self.require()
            if not self._token:
                raise RuntimeError("no active control lease")
            self._deadline = self._clock() + ttl_s
            return self.snapshot()

    def release(self):
        with self._lock:
            self.require()
            if not self._token:
                raise RuntimeError("no active control lease")
            self._token = self._owner = None
            self._latched = False
            return self.snapshot()

    def snapshot(self):
        with self._lock:
            self._expire()
            return {
                "owner": self._owner,
                "active": self._token is not None,
                "expired": self._latched,
                "remaining_s": max(0.0, self._deadline - self._clock()) if self._token else 0.0,
            }

    def external_stop(self):
        """A stop from outside the owner ends the lease and prevents automatic continuation."""
        with self._lock:
            if self._token and not secrets.compare_digest(_TOKEN.get() or "", self._token):
                self._token = self._owner = None
                self._latched = True
