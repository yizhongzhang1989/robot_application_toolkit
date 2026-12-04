"""Local cross-process state; importing this package neither starts nor connects."""

from .client_utils import RobotStatusClient
from .redis_backend import RedisBackend, StoreError

__all__ = ["RobotStatusClient", "RedisBackend", "StoreError"]
