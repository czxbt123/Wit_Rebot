"""Regression tests owned by the optional visualization package."""

import contextlib
import io
import os
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

import numpy as np
import pinocchio as pin


PROJECT_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PROJECT_ROOT / "WIT_pinocchio"))
sys.path.insert(0, str(PROJECT_ROOT / "WIT_visualization"))

from wit_pinocchio.kinematics import (  # noqa: E402
    compute_fk,
    load_robot_model,
)
from wit_visualization.meshcat import (  # noqa: E402
    fk_viewer,
    frame_viewer,
    ik_viewer,
    trajectory_viewer,
)


URDF = PROJECT_ROOT / "WIT_description/urdf/Wit_Rebot_DM.urdf"


@unittest.skipIf("test double" in pin.__version__, "Requires native Pinocchio")
class MeshcatViewerMappingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = load_robot_model(str(URDF))
        cls.frame_id = cls.model.getFrameId("tcp_link")

    def test_ik_viewer_pads_only_arm_angles_for_display(self):
        seed = pin.neutral(self.model)
        seed[6:] = [.01, -.01]
        pos, rot, _ = compute_fk(self.model, seed, frame_name="tcp_link")
        result = ik_viewer.solve_arm_ik(
            self.model, self.frame_id, seed, pos, rot,
        )
        self.assertTrue(result.success)
        self.assertEqual(result.q.shape, (8,))
        np.testing.assert_array_equal(result.q[6:], [0, 0])

    def test_fk_viewer_maps_gripper_motor_to_both_fingers(self):
        viz = Mock(model=self.model)

        def fk(model, q):
            return compute_fk(model, q, frame_name="tcp_link")

        with patch.object(fk_viewer, "Visualizer", return_value=viz), \
                patch.object(fk_viewer, "get_arm_joint_count", return_value=6), \
                patch.object(fk_viewer, "compute_fk", side_effect=fk), \
                patch.object(fk_viewer.signal, "signal"), \
                patch.object(fk_viewer.time, "sleep"), \
                patch.dict(os.environ, {
                    "WIT_ROBOT_PROFILE": str(
                        PROJECT_ROOT / "configs/robots/Wit_Rebot_DM_v1.yaml"
                    )
                }), \
                patch("builtins.input", side_effect=[
                    "30 0 0 0 0 0",
                    "30 0 0 0 0 0 180",
                    "q",
                ]), \
                contextlib.redirect_stdout(io.StringIO()):
            fk_viewer.main()
        six = viz.update.call_args_list[1].args[0]
        seven = viz.update.call_args_list[2].args[0]
        np.testing.assert_allclose(six[:6], seven[:6])
        opening = np.pi / 5.0 * .0285
        np.testing.assert_allclose(seven[6:], [opening, -opening])

    def test_frame_viewer_reports_expected_tcp_link_offset(self):
        q = pin.neutral(self.model)
        poses = frame_viewer.compute_frame_poses(
            self.model, q, ("link6", "tcp_link"),
        )
        link6_from_tcp = poses["link6"].inverse() * poses["tcp_link"]
        np.testing.assert_allclose(
            link6_from_tcp.translation, [0.0, 0.0, 0.15539], atol=1e-10,
        )
        self.assertAlmostEqual(
            np.linalg.norm(link6_from_tcp.translation), 0.15539, places=10,
        )

    def test_frame_viewer_includes_all_six_arm_joint_frames(self):
        self.assertEqual(
            frame_viewer.DEFAULT_FRAMES,
            (
                "base_link",
                "joint1", "joint2", "joint3",
                "joint4", "joint5", "joint6",
                "tcp_link",
            ),
        )

    def test_trajectory_viewer_keeps_fingers_out_of_null_space(self):
        q_start = pin.neutral(self.model)
        q_start[1:3] = [-.7, -1.1]
        q_end = q_start.copy()
        q_end[0] = .02
        target = pin.SE3(compute_fk(
            self.model, q_end, frame_name="tcp_link",
        )[2])
        solved, success = trajectory_viewer._solve_ik(
            self.model,
            self.frame_id,
            target,
            q_start,
            trajectory_viewer.IKParams(),
        )
        self.assertTrue(success)
        np.testing.assert_array_equal(solved[6:], [0, 0])


if __name__ == "__main__":
    unittest.main()
