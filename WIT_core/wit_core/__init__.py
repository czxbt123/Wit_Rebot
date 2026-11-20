"""Python configuration and safety metadata consumed by the Web frontend."""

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
