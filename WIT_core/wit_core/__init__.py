"""Shared robot configuration consumed by runtime tools and Web clients."""

from .config.robot import (
    PROTOCOL_NAME,
    TRANSPORT_NAME,
    joint_config,
    load_robot_profile,
)
from .config.effective import effective_profile, repository_root

__all__ = [
    "PROTOCOL_NAME",
    "TRANSPORT_NAME",
    "joint_config",
    "load_robot_profile",
    "effective_profile",
    "repository_root",
]
