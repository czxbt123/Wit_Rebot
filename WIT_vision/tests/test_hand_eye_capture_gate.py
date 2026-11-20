import unittest

import cv2
import numpy as np

from wit_vision.calibration.hand_eye_capture_gate import HandEyeAutoCaptureGate
from wit_vision.calibration.robot_pose import RobotPose
from wit_vision.geometry.transforms import make_transform


def robot_pose(
    *,
    joint_value=0.0,
    velocity=0.0,
    translation=(0.0, 0.0, 0.0),
    rotation_deg=0.0,
    state="active",
):
    rotation, _ = cv2.Rodrigues(
        np.asarray([0.0, 0.0, np.radians(rotation_deg)], dtype=float)
    )
    return RobotPose(
        base_from_gripper=make_transform(rotation, np.asarray(translation)),
        joints_rad=np.full(6, joint_value, dtype=float),
        velocities_rad_s=np.full(6, velocity, dtype=float),
        runtime_state=state,
    )


class HandEyeCaptureGateTests(unittest.TestCase):
    def test_captures_after_settle_then_requires_new_pose(self):
        gate = HandEyeAutoCaptureGate(
            settle_seconds=0.5,
            minimum_translation_change_m=0.03,
            minimum_rotation_change_deg=10.0,
        )
        first = robot_pose()
        self.assertFalse(gate.update(first, 0.0).ready)
        self.assertFalse(gate.update(first, 0.3).ready)
        self.assertTrue(gate.update(first, 0.6).ready)
        gate.mark_captured(first)
        self.assertIn("re-arm", gate.update(first, 1.0).reason)

        moving = robot_pose(
            joint_value=0.1,
            velocity=0.1,
            translation=(0.04, 0.0, 0.0),
        )
        self.assertEqual(gate.update(moving, 1.1).reason, "moving")
        stopped = robot_pose(joint_value=0.1, translation=(0.04, 0.0, 0.0))
        self.assertFalse(gate.update(stopped, 1.2).ready)
        self.assertTrue(gate.update(stopped, 1.8).ready)

    def test_rejects_similar_pose_and_inactive_runtime(self):
        gate = HandEyeAutoCaptureGate(settle_seconds=0.0)
        first = robot_pose()
        gate.seed_last_captured(first.base_from_gripper)
        inactive = robot_pose(state="ready", translation=(0.04, 0.0, 0.0))
        self.assertIn("waiting runtime", gate.update(inactive, 0.0).reason)

        similar = robot_pose(translation=(0.015, 0.0, 0.0))
        gate.update(similar, 0.1)
        decision = gate.update(similar, 0.2)
        self.assertFalse(decision.ready)
        self.assertIn("too similar", decision.reason)

    def test_restarts_hold_on_slow_cumulative_joint_drift(self):
        gate = HandEyeAutoCaptureGate(
            settle_seconds=3.0,
            maximum_joint_delta_rad=0.003,
            maximum_settle_drift_rad=0.002,
        )
        self.assertFalse(gate.update(robot_pose(joint_value=0.0), 0.0).ready)
        self.assertFalse(gate.update(robot_pose(joint_value=0.001), 1.0).ready)

        decision = gate.update(robot_pose(joint_value=0.0025), 2.0)
        self.assertFalse(decision.ready)
        self.assertIn("settling drift", decision.reason)

        stopped = robot_pose(joint_value=0.0025)
        self.assertFalse(gate.update(stopped, 4.0).ready)
        self.assertTrue(gate.update(stopped, 5.1).ready)


if __name__ == "__main__":
    unittest.main()
