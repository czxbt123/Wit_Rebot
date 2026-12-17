import unittest

import cv2
import numpy as np
import yaml

from wit_vision.calibration.hand_eye import (
    HandEyeSample,
    robust_upper_outlier_mask,
    solve_all_methods,
    static_board_residuals,
)
from wit_vision.geometry.transforms import (
    invert_transform,
    make_transform,
    rotation_error_deg,
)


def transform(rotvec, translation):
    rotation, _ = cv2.Rodrigues(np.asarray(rotvec, dtype=float))
    return make_transform(rotation, translation)


class HandEyeTests(unittest.TestCase):
    def test_robust_upper_outlier_mask_rejects_only_large_tail(self):
        values = np.asarray([0.0020, 0.0022, 0.0018, 0.0021, 0.0092])
        mask, stats = robust_upper_outlier_mask(
            values, mad_scale=3.0, minimum_scale=0.00005
        )
        self.assertEqual(mask.tolist(), [False, False, False, False, True])
        self.assertGreater(stats["threshold"], 0.0022)
        self.assertLess(stats["threshold"], 0.0092)

    def test_synthetic_eye_in_hand_solution(self):
        gripper_from_camera = transform([0.12, -0.08, 0.04], [0.035, -0.012, 0.075])
        base_from_target = transform([0.03, 0.02, -0.04], [0.42, 0.05, 0.18])
        samples = []
        for index in range(18):
            phase = index / 17.0
            base_from_gripper = transform(
                [0.5 * np.sin(index * 0.7), 0.45 * np.cos(index * 0.5), -0.3 + 0.6 * phase],
                [0.18 + 0.10 * np.sin(index * 0.4), -0.12 + 0.08 * np.cos(index * 0.6), 0.30 + 0.07 * np.sin(index * 0.3)],
            )
            camera_from_target = (
                invert_transform(gripper_from_camera)
                @ invert_transform(base_from_gripper)
                @ base_from_target
            )
            samples.append(HandEyeSample(base_from_gripper, camera_from_target, str(index)))
        solutions = solve_all_methods(samples)
        best = solutions[0]
        translation_error = np.linalg.norm(
            best.gripper_from_camera[:3, 3] - gripper_from_camera[:3, 3]
        )
        rotation_error = rotation_error_deg(
            best.gripper_from_camera[:3, :3], gripper_from_camera[:3, :3]
        )
        self.assertLess(translation_error, 1e-5)
        self.assertLess(rotation_error, 1e-4)
        yaml.safe_dump(best.to_dict())
        translations, rotations = static_board_residuals(
            samples, best.gripper_from_camera
        )
        self.assertEqual(translations.shape, (18,))
        self.assertEqual(rotations.shape, (18,))
        self.assertLess(float(np.max(translations)), 1e-5)


if __name__ == "__main__":
    unittest.main()
