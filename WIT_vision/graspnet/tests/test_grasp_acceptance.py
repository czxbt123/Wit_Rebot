#!/usr/bin/env python3

import unittest

import numpy as np

from WIT_vision.graspnet.tools.Wit_Rebot_grasp_execute import _arm_acceptance


class GraspAcceptanceTest(unittest.TestCase):
    def test_contact_residual_inside_two_mm_is_accepted(self):
        normal = np.array([0.0, 0.0, 1.0])
        _arm_acceptance(
            0.003, 1.9, 0.006, "grasp",
            position_limit_mm=2.0,
            joint_limit_rad=0.015,
            orientation_limit_rad=0.015,
            position_error_vector_mm=np.array([1.0, 0.0, 1.6155]),
            support_normal=normal,
            support_down_limit_mm=8.0,
            support_up_limit_mm=4.0,
            lateral_limit_mm=2.0,
        )

    def test_lateral_contact_error_is_still_rejected(self):
        with self.assertRaisesRegex(RuntimeError, "endpoint outside grasp limits"):
            _arm_acceptance(
                0.003, 2.6, 0.006, "grasp",
                position_limit_mm=2.0,
                joint_limit_rad=0.015,
                orientation_limit_rad=0.015,
                position_error_vector_mm=np.array([2.1, 0.0, 1.5]),
                support_normal=np.array([0.0, 0.0, 1.0]),
                support_down_limit_mm=8.0,
                support_up_limit_mm=4.0,
                lateral_limit_mm=2.0,
            )

    def test_recorded_two_point_five_mm_contact_error_is_rejected(self):
        with self.assertRaisesRegex(RuntimeError, "endpoint outside grasp limits"):
            _arm_acceptance(
                0.003388, 2.542, 0.006595, "grasp",
                position_limit_mm=2.0,
                joint_limit_rad=0.015,
                orientation_limit_rad=0.015,
                position_error_vector_mm=np.array([1.449, 0.0, 2.089]),
                support_normal=np.array([0.0, 0.0, 1.0]),
                support_down_limit_mm=8.0,
                support_up_limit_mm=4.0,
                lateral_limit_mm=2.0,
            )


if __name__ == "__main__":
    unittest.main()
