"""ROS-free client with explicit per-client connection/prefix and real timeouts."""

from .redis_backend import RedisBackend


class RobotStatusClient:
    def __init__(self, node=None, *, auto_spin=None, **kwargs):
        # node/auto_spin retained for callers of the reference client; no spinning needed.
        self.node = node
        self._redis_backend = RedisBackend(**kwargs)

    def set_status(self, namespace, key, value, *, persistent=False, ttl_s=None):
        return self._redis_backend.set_status(
            namespace, key, value, persistent=persistent, ttl_s=ttl_s
        )

    def get_status(self, namespace, key):
        return self._redis_backend.get_status(namespace, key)

    def get_entry(self, namespace, key):
        return self._redis_backend.get_entry(namespace, key)

    def list_status(self, namespace=None):
        return self._redis_backend.list_status(namespace)

    def delete_status(self, namespace, key=""):
        return self._redis_backend.delete_status(namespace, key)

    def get_namespaces(self):
        return self._redis_backend.get_namespaces()

    def events(self):
        return self._redis_backend.events()

    def shutdown(self):
        self._redis_backend.close()


def set_to_status(namespace, key, value, *, key_prefix=None, **kwargs):
    client = RobotStatusClient(key_prefix=key_prefix, **kwargs)
    try:
        return client.set_status(namespace, key, value)
    finally:
        client.shutdown()


def get_from_status(namespace, key, *, key_prefix=None, **kwargs):
    client = RobotStatusClient(key_prefix=key_prefix, **kwargs)
    try:
        return client.get_status(namespace, key)
    finally:
        client.shutdown()
