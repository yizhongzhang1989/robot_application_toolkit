"""Namespaced state and atomic metadata/notification transactions on Redis."""

import math
import os
import time
from contextlib import contextmanager
from urllib.parse import quote, unquote

import redis

from . import codec


class StoreError(RuntimeError):
    """Store unavailable or corrupt; different from an absent key (None)."""


_SET = """
redis.call('SET', KEYS[1], ARGV[1])
if tonumber(ARGV[2]) > 0 then redis.call('PEXPIRE', KEYS[1], ARGV[2]) end
if ARGV[3] == '1' then redis.call('HSET', KEYS[2], KEYS[1], ARGV[1])
else redis.call('HDEL', KEYS[2], KEYS[1]) end
local revision = redis.call('INCR', KEYS[3])
redis.call('SET', KEYS[4], '1')
local event = ARGV[4] .. ',"revision":' .. revision .. '}'
redis.call('PUBLISH', KEYS[5], event)
return revision
"""
_DELETE = """
local changed = redis.call('DEL', KEYS[1]) + redis.call('HDEL', KEYS[2], KEYS[1])
if changed == 0 then return 0 end
local revision = redis.call('INCR', KEYS[3])
redis.call('SET', KEYS[4], '1')
local event = ARGV[1] .. ',"revision":' .. revision .. '}'
redis.call('PUBLISH', KEYS[5], event)
return 1
"""
_RESTORE = """
if redis.call('EXISTS', KEYS[2]) == 1 then return 0 end
local count = 0
for i = 1, #ARGV, 2 do
  if redis.call('SET', ARGV[i], ARGV[i+1], 'NX') then
    redis.call('HSET', KEYS[1], ARGV[i], ARGV[i+1]); count = count + 1
  end
end
redis.call('SET', KEYS[2], '1')
return count
"""


class RedisBackend:
    def __init__(
        self,
        host="127.0.0.1",
        port=6379,
        db=0,
        password=None,
        key_prefix=None,
        timeout_sec=1.0,
    ):
        if key_prefix is None:
            key_prefix = os.getenv(
                "ROBOT_REDIS_PREFIX", "robot_status_domain_" + os.getenv("ROS_DOMAIN_ID", "0")
            )
        if not isinstance(key_prefix, str) or not key_prefix.strip():
            raise ValueError("key_prefix must not be empty")
        if not math.isfinite(timeout_sec) or timeout_sec <= 0:
            raise ValueError("timeout_sec must be positive")
        self.key_prefix = key_prefix
        self.prefix = quote(key_prefix, safe="") + ":"
        self.data_prefix = self.prefix + "data:"
        self.persistent_key = self.prefix + "persistent"
        self.initialized_key = self.prefix + "initialized"
        self.channel = self.prefix + "events"
        self.revision_key = self.prefix + "revision"
        self.redis = redis.Redis(
            host=host,
            port=port,
            db=db,
            password=password,
            socket_timeout=timeout_sec,
            socket_connect_timeout=timeout_sec,
            decode_responses=True,
            retry_on_timeout=False,
        )

    def _call(self, function, *args, **kwargs):
        try:
            return function(*args, **kwargs)
        except redis.RedisError as exc:
            raise StoreError("Redis operation failed") from exc

    def ping(self):
        return self._call(self.redis.ping)

    def _key(self, namespace, key):
        if any(not isinstance(v, str) or not v or len(v) > 1024 for v in (namespace, key)):
            raise ValueError(
                "namespace and key must be nonempty strings of at most 1024 characters"
            )
        return self.data_prefix + quote(namespace, safe="") + ":" + quote(key, safe="")

    def _parts(self, key):
        namespace, name = key[len(self.data_prefix) :].split(":", 1)
        return unquote(namespace), unquote(name)

    def _keys(self, key):
        return [key, self.persistent_key, self.revision_key, self.initialized_key, self.channel]

    @staticmethod
    def unpack(raw):
        try:
            envelope = codec.loads(raw)
            if envelope["schema_version"] != 1 or type(envelope["persistent"]) is not bool:
                raise ValueError("Unsupported envelope")
            stamp = envelope["timestamp"]
            if type(stamp) not in (int, float) or not math.isfinite(stamp) or stamp <= 0:
                raise ValueError("Invalid timestamp")
            return {**envelope, "value": codec.decode(envelope["value"])}
        except (ValueError, KeyError, TypeError, RecursionError) as exc:
            raise StoreError("Stored value is not a valid version 1 envelope") from exc

    def set_status(self, namespace, key, value, *, persistent=False, ttl_s=None, timestamp=None):
        if type(persistent) is not bool:
            raise ValueError("persistent must be boolean")
        if ttl_s is not None and (not math.isfinite(ttl_s) or ttl_s <= 0 or persistent):
            raise ValueError("TTL must be positive and cannot be combined with persistence")
        timestamp = time.time() if timestamp is None else timestamp
        if type(timestamp) not in (int, float) or not math.isfinite(timestamp) or timestamp <= 0:
            raise ValueError("Invalid source timestamp")
        raw = codec.dumps(
            {
                "schema_version": 1,
                "value": codec.encode(value),
                "timestamp": timestamp,
                "persistent": persistent,
            }
        )
        event = codec.dumps({"operation": "set", "namespace": namespace, "key": key})
        keys = self._keys(self._key(namespace, key))
        self._call(
            self.redis.eval,
            _SET,
            len(keys),
            *keys,
            raw,
            max(1, int(ttl_s * 1000)) if ttl_s is not None else 0,
            int(persistent),
            event[:-1],
        )
        return True

    def get_entry(self, namespace, key):
        raw = self._call(self.redis.get, self._key(namespace, key))
        return None if raw is None else self.unpack(raw)

    def get_status(self, namespace, key):
        entry = self.get_entry(namespace, key)
        return None if entry is None else entry["value"]

    def _scan(self, namespace=None):
        pattern = self.data_prefix + (quote(namespace, safe="") + ":" if namespace else "") + "*"
        try:
            yield from self.redis.scan_iter(match=pattern, count=100)
        except redis.RedisError as exc:
            raise StoreError("Redis scan failed") from exc

    def list_status(self, namespace=None):
        result = {}
        for key in self._scan(namespace):
            raw = self._call(self.redis.get, key)
            if raw is not None:
                ns, name = self._parts(key)
                result.setdefault(ns, {})[name] = self.unpack(raw)
        return result

    def get_namespaces(self):
        return sorted({self._parts(key)[0] for key in self._scan()})

    def delete_status(self, namespace, key=""):
        keys = [self._key(namespace, key)] if key else list(self._scan(namespace))
        if not namespace:
            raise ValueError("Deleting all namespaces is not supported")
        deleted = False
        for stored_key in keys:
            _, name = self._parts(stored_key)
            event = codec.dumps({"operation": "delete", "namespace": namespace, "key": name})
            script_keys = self._keys(stored_key)
            deleted |= bool(
                self._call(self.redis.eval, _DELETE, len(script_keys), *script_keys, event[:-1])
            )
        return deleted

    @contextmanager
    def events(self):
        """PubSub has no replay guarantee; consumers rescan after reconnect/gaps."""
        subscription = self.redis.pubsub(ignore_subscribe_messages=True)
        try:
            self._call(subscription.subscribe, self.channel)
            # Complete the subscription handshake before a caller publishes.
            self._call(subscription.get_message, timeout=1.0)
            yield subscription
        finally:
            subscription.close()

    def persistent_snapshot(self):
        return self._call(self.redis.hgetall, self.persistent_key)

    def restore_snapshot(self, snapshot):
        arguments = []
        for key, raw in snapshot.items():
            if (
                not key.startswith(self.data_prefix)
                or len(key[len(self.data_prefix) :].split(":")) != 2
            ):
                raise ValueError("Snapshot belongs to a different prefix")
            if not self.unpack(raw)["persistent"]:
                raise ValueError("Snapshot contains transient state")
            arguments.extend((key, raw))
        return self._call(
            self.redis.eval, _RESTORE, 2, self.persistent_key, self.initialized_key, *arguments
        )

    def close(self):
        self.redis.close()


def get_redis_backend(host="127.0.0.1", port=6379, db=0, password=None, key_prefix=None, **kwargs):
    return RedisBackend(host, port, db, password, key_prefix, **kwargs)


def is_redis_available(**kwargs):
    backend = RedisBackend(**kwargs)
    try:
        return backend.ping()
    except StoreError:
        return False
    finally:
        backend.close()
