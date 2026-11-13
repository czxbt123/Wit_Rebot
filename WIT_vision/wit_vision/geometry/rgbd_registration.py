"""Metric projection and registration between color and depth optical frames."""

from __future__ import annotations

import cv2
import numpy as np

from ..camera import CameraIntrinsics, RgbdCalibration
from .transforms import transform_points


def deproject_pixels(
    pixels_uv: np.ndarray,
    depth_m: np.ndarray,
    intrinsics: CameraIntrinsics,
) -> np.ndarray:
    pixels = np.asarray(pixels_uv, dtype=np.float64).reshape(-1, 2)
    depths = np.asarray(depth_m, dtype=np.float64).reshape(-1)
    if pixels.shape[0] != depths.size:
        raise ValueError("pixel and depth counts differ")
    if np.any(~np.isfinite(depths)) or np.any(depths <= 0):
        raise ValueError("depth values must be finite and positive")

    normalized = cv2.undistortPoints(
        pixels.reshape(-1, 1, 2),
        intrinsics.matrix,
        intrinsics.distortion_array,
    ).reshape(-1, 2)
    return np.column_stack(
        (normalized[:, 0] * depths, normalized[:, 1] * depths, depths)
    )


def project_points(points: np.ndarray, intrinsics: CameraIntrinsics) -> np.ndarray:
    xyz = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    if np.any(~np.isfinite(xyz)) or np.any(xyz[:, 2] <= 0):
        raise ValueError("points must be finite and in front of the camera")
    pixels, _ = cv2.projectPoints(
        xyz,
        np.zeros(3),
        np.zeros(3),
        intrinsics.matrix,
        intrinsics.distortion_array,
    )
    return pixels.reshape(-1, 2)


def register_depth_to_color(
    depth_mm: np.ndarray,
    calibration: RgbdCalibration,
    minimum_mm: float = 100.0,
    maximum_mm: float = 5000.0,
) -> np.ndarray:
    """Z-buffer a depth image into the color image plane.

    The result uses millimetres and zero for pixels with no mapped depth.
    """

    if calibration.color is None:
        raise ValueError("color intrinsics are required for RGB-D registration")
    depth = np.asarray(depth_mm, dtype=np.float32)
    if depth.shape != (calibration.depth.height, calibration.depth.width):
        raise ValueError("depth image shape does not match depth intrinsics")

    rows, cols = np.nonzero(
        np.isfinite(depth) & (depth >= minimum_mm) & (depth <= maximum_mm)
    )
    output = np.zeros(
        (calibration.color.height, calibration.color.width), dtype=np.float32
    )
    if rows.size == 0:
        return output

    pixels = np.column_stack((cols, rows))
    points_depth = deproject_pixels(
        pixels, depth[rows, cols].astype(np.float64) / 1000.0, calibration.depth
    )
    points_color = transform_points(calibration.depth_to_color, points_depth)
    in_front = points_color[:, 2] > 0
    points_color = points_color[in_front]
    if points_color.size == 0:
        return output
    color_pixels = np.rint(project_points(points_color, calibration.color)).astype(int)
    inside = (
        (color_pixels[:, 0] >= 0)
        & (color_pixels[:, 0] < calibration.color.width)
        & (color_pixels[:, 1] >= 0)
        & (color_pixels[:, 1] < calibration.color.height)
    )
    color_pixels = color_pixels[inside]
    z_mm = points_color[inside, 2] * 1000.0
    # Explicit z-buffer: repeated advanced-index assignment has undefined
    # collision order, while minimum.at guarantees that the nearest surface
    # wins for every output pixel.
    z_buffer = np.full(output.shape, np.inf, dtype=np.float32)
    np.minimum.at(z_buffer, (color_pixels[:, 1], color_pixels[:, 0]), z_mm)
    populated = np.isfinite(z_buffer)
    output[populated] = z_buffer[populated]
    return output


def color_pixel_to_point(
    registered_depth_mm: np.ndarray,
    pixel_uv: tuple[int, int],
    color_intrinsics: CameraIntrinsics,
    window_radius: int = 2,
) -> np.ndarray:
    """Return a color-frame XYZ point using a robust local depth median."""

    depth = np.asarray(registered_depth_mm, dtype=np.float32)
    if depth.shape != (color_intrinsics.height, color_intrinsics.width):
        raise ValueError("registered depth shape does not match color intrinsics")
    u, v = (int(pixel_uv[0]), int(pixel_uv[1]))
    if not (0 <= u < depth.shape[1] and 0 <= v < depth.shape[0]):
        raise ValueError("color pixel is outside the image")
    x0, x1 = max(0, u - window_radius), min(depth.shape[1], u + window_radius + 1)
    y0, y1 = max(0, v - window_radius), min(depth.shape[0], v + window_radius + 1)
    values = depth[y0:y1, x0:x1]
    valid = values[np.isfinite(values) & (values > 0)]
    if valid.size == 0:
        raise ValueError("no valid registered depth near the color pixel")
    z_m = float(np.median(valid)) / 1000.0
    return deproject_pixels(np.array([[u, v]]), np.array([z_m]), color_intrinsics)[0]
