"""DM seven-motor to eight-coordinate URDF mapping regressions."""

from pathlib import Path
import unittest
import numpy as np
import yaml

from wit_pinocchio.kinematics import load_robot_model
from wit_pinocchio.mapping import (
    gripper_motor_to_model_positions,
    model_gripper_to_motor_angle,
    motor_positions_to_model_q,
)


ROOT = Path(__file__).resolve().parents[2]
URDF = ROOT.parent / "WIT_description/urdf/Wit_Rebot_DM.urdf"
DEPLOYMENT = ROOT.parent / "configs/deployments/Wit_Rebot_DM_linux.yaml"


class DmJointMappingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = load_robot_model(str(URDF))
        with (ROOT.parent / "configs/robots/Wit_Rebot_DM_v1.yaml").open(
            encoding="utf-8"
        ) as stream:
            cls.config = yaml.safe_load(stream)

    def test_six_arm_angles_leave_gripper_closed(self):
        values = np.array([.1, -.2, -.3, .4, -.5, .6])
        q = motor_positions_to_model_q(
            values, model=self.model, config=self.config
        )
        np.testing.assert_allclose(q[:6], values)
        np.testing.assert_array_equal(q[6:], [0., 0.])

    def test_canonical_robot_profile_has_dm_product_identity(self):
        profile = self.config
        joints = profile["joints"]
        self.assertEqual([joint["motor_model"] for joint in joints],
                         ["J4340P"] * 3 + ["J4310"] * 4)
        self.assertEqual(profile["protocol"], "DM_native")
        self.assertNotIn("transport", profile)
        with DEPLOYMENT.open(encoding="utf-8") as stream:
            deployment = yaml.safe_load(stream)
        self.assertEqual(
            deployment["runtime"]["transport"]["type"],
            "dm_usb2can_serial",
        )

    def test_closed_open_and_half_open_gripper(self):
        expected = (
            (0.0, 0.0),
            (2.5, 0.01425),
            (5.0, 0.0285),
        )
        for motor_angle, left in expected:
            with self.subTest(motor_angle=motor_angle):
                q = motor_positions_to_model_q(
                    [0., 0., 0., 0., 0., 0., motor_angle],
                    model=self.model,
                    config=self.config,
                )
                np.testing.assert_allclose(q[6:], [left, -left])
                self.assertAlmostEqual(
                    model_gripper_to_motor_angle(left, self.config), motor_angle
                )

    def test_named_gripper_mapping_matches_q_order(self):
        positions = gripper_motor_to_model_positions(2.5, self.config)
        self.assertEqual(set(positions), {"finger_left", "finger_right"})
        self.assertAlmostEqual(positions["finger_left"], .01425)
        self.assertAlmostEqual(positions["finger_right"], -.01425)

    def test_rejects_invalid_shapes_and_nonfinite_values(self):
        invalid = (
            [], [0.] * 5, [0.] * 8,
            [0., 0., 0., 0., 0., np.nan],
            [0., 0., 0., 0., 0., 0., np.inf],
        )
        for values in invalid:
            with self.subTest(values=values), self.assertRaises(ValueError):
                motor_positions_to_model_q(
                    values, model=self.model, config=self.config
                )

    def test_rejects_arm_and_gripper_limit_violations(self):
        invalid = (
            [2.9, 0., 0., 0., 0., 0.],
            [0., .01, 0., 0., 0., 0.],
            [0., 0., 0., 0., 0., 0., -.01],
            [0., 0., 0., 0., 0., 0., 5.01],
        )
        for values in invalid:
            with self.subTest(values=values), self.assertRaises(ValueError):
                motor_positions_to_model_q(
                    values, model=self.model, config=self.config
                )

    def test_rejects_left_finger_limit_violations(self):
        for position in (-.001, .029, np.nan):
            with self.subTest(position=position), self.assertRaises(ValueError):
                model_gripper_to_motor_angle(position, self.config)

if __name__ == "__main__":
    unittest.main()
