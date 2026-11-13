import unittest

import numpy as np

from wit_vision.camera import CameraIntrinsics, RgbdCalibration
from wit_vision.geometry import (
    color_pixel_to_point,
    invert_transform,
    make_transform,
    register_depth_to_color,
    transform_points,
)


class GeometryTests(unittest.TestCase):
    def test_transform_inverse_round_trip(self):
        angle = np.radians(23.0)
        rotation = np.array(
            [[np.cos(angle), -np.sin(angle), 0.0], [np.sin(angle), np.cos(angle), 0.0], [0.0, 0.0, 1.0]]
        )
        transform = make_transform(rotation, [0.1, -0.2, 0.3])
        points = np.array([[0.2, 0.4, 0.8], [-0.1, 0.3, 0.5]])
        restored = transform_points(
            invert_transform(transform), transform_points(transform, points)
        )
        np.testing.assert_allclose(restored, points, atol=1e-10)

    def test_identity_rgbd_registration(self):
        intrinsics = CameraIntrinsics(3, 3, 2.0, 2.0, 1.0, 1.0)
        calibration = RgbdCalibration(intrinsics, intrinsics, np.eye(4))
        depth = np.full((3, 3), 1000.0, dtype=np.float32)
        registered = register_depth_to_color(depth, calibration)
        np.testing.assert_allclose(registered, depth, atol=1e-4)
        point = color_pixel_to_point(registered, (1, 1), intrinsics, 0)
        np.testing.assert_allclose(point, [0.0, 0.0, 1.0], atol=1e-8)

    def test_registration_keeps_nearest_colliding_depth(self):
        depth_intrinsics = CameraIntrinsics(2, 1, 1.0, 1.0, 0.0, 0.0)
        color_intrinsics = CameraIntrinsics(1, 1, 0.1, 0.1, 0.0, 0.0)
        calibration = RgbdCalibration(
            color_intrinsics,
            depth_intrinsics,
            np.eye(4),
        )
        registered = register_depth_to_color(
            np.array([[500.0, 1000.0]], dtype=np.float32), calibration
        )
        self.assertEqual(registered[0, 0], 500.0)


if __name__ == "__main__":
    unittest.main()
