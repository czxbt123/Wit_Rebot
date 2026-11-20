import unittest

import cv2
import numpy as np

from wit_vision.calibration.auto_capture import (
    AutoCaptureGate,
    board_sharpness,
    normalized_corner_displacement,
)
from wit_vision.calibration.charuco import CharucoObservation


def make_observation(offset_x=0.0, offset_y=0.0):
    corners = np.asarray(
        [
            [20, 20],
            [40, 20],
            [60, 20],
            [80, 20],
            [20, 40],
            [40, 40],
            [60, 40],
            [80, 40],
        ],
        dtype=np.float32,
    )
    corners += np.asarray([offset_x, offset_y], dtype=np.float32)
    return CharucoObservation(
        corners=corners,
        ids=np.arange(len(corners), dtype=np.int32),
        marker_count=4,
    )


class AutoCaptureTests(unittest.TestCase):
    def test_normalized_corner_displacement(self):
        first = make_observation()
        second = make_observation(offset_x=10.0)
        displacement = normalized_corner_displacement(first, second, (100, 100))
        self.assertAlmostEqual(displacement, 0.1, places=6)

    def test_board_sharpness_distinguishes_flat_and_edged_regions(self):
        observation = make_observation()
        flat = np.full((100, 100, 3), 127, dtype=np.uint8)
        edged = flat.copy()
        cv2.rectangle(edged, (15, 15), (85, 45), (0, 0, 0), 3)
        self.assertEqual(board_sharpness(flat, observation), 0.0)
        self.assertGreater(board_sharpness(edged, observation), 100.0)

    def test_gate_requires_stability_and_rejects_duplicate_view(self):
        image = np.full((100, 100, 3), 127, dtype=np.uint8)
        first = make_observation()
        gate = AutoCaptureGate(
            image_size=(100, 100),
            minimum_corners=8,
            minimum_sharpness=0.0,
            stable_frames=2,
            maximum_frame_motion=0.001,
            minimum_view_change=0.05,
            minimum_interval_s=1.0,
        )

        self.assertFalse(gate.evaluate(image, first, 0.0).should_capture)
        accepted = gate.evaluate(image, first, 0.1)
        self.assertTrue(accepted.should_capture)
        gate.mark_captured(first, 0.1)

        duplicate = gate.evaluate(image, first, 2.0)
        self.assertFalse(duplicate.should_capture)
        self.assertIn("new view", duplicate.reason)

        moved = make_observation(offset_x=10.0)
        self.assertFalse(gate.evaluate(image, moved, 3.0).should_capture)
        self.assertTrue(gate.evaluate(image, moved, 3.1).should_capture)


if __name__ == "__main__":
    unittest.main()
