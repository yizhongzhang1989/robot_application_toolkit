"""Explicit, ROS-independent configuration shared by application nodes."""

from .config import ConfigError, ConfigManager, RobotConfig, get_config

__all__ = ["ConfigError", "ConfigManager", "RobotConfig", "get_config"]
