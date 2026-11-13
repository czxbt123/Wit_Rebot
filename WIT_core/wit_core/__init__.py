"""Cross-platform reusable core for the WIT robot arm."""

from .config.robot import (
    PROTOCOL_NAME,
    TRANSPORT_NAME,
    joint_config,
    load_robot_profile,
)

__all__ = [
    "PROTOCOL_NAME",
    "TRANSPORT_NAME",
    "joint_config",
    "load_robot_profile",
]
