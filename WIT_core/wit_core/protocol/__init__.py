"""Pure protocol codecs with no serial, Web or ROS dependency."""

from .wit_compatible import CanFrame, Limits

__all__ = ["CanFrame", "Limits"]
