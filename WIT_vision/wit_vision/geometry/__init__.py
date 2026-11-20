"""Coordinate transforms and lazily loaded RGB-D registration helpers."""

from .transforms import (
    average_transforms,
    invert_transform,
    make_transform,
    rotation_error_deg,
    transform_points,
)


_RGBD_EXPORTS = {
    "color_pixel_to_point",
    "deproject_pixels",
    "project_points",
    "register_depth_to_color",
}


def __getattr__(name: str):
    """Avoid importing OpenCV when only rigid transforms are required."""

    if name in _RGBD_EXPORTS:
        from . import rgbd_registration

        return getattr(rgbd_registration, name)
    raise AttributeError(name)

__all__ = [
    "average_transforms",
    "color_pixel_to_point",
    "deproject_pixels",
    "invert_transform",
    "make_transform",
    "project_points",
    "register_depth_to_color",
    "rotation_error_deg",
    "transform_points",
]
