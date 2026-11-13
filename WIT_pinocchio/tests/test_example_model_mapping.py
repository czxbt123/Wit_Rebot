"""Regression tests for the WIT Pinocchio model layout."""

from pathlib import Path
import tomllib
import unittest

import pinocchio as pin

from wit_pinocchio.kinematics import get_arm_joint_count, load_robot_model


ROOT = Path(__file__).resolve().parents[1]
URDF = ROOT.parent / "WIT_description/urdf/ReBot_Arm_WIT.urdf"


@unittest.skipIf("test double" in pin.__version__, "Requires native Pinocchio")
class ExampleModelMappingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = load_robot_model(str(URDF))
        cls.frame_id = cls.model.getFrameId("end_link")

    def test_model_has_six_arm_variables_and_two_finger_variables(self):
        self.assertEqual((self.model.nq, self.model.nv), (8, 8))
        self.assertEqual(get_arm_joint_count(self.model, self.frame_id), 6)
        self.assertEqual(
            list(self.model.names)[1:7],
            [f"joint{i}" for i in range(1, 7)],
        )
        for joint in self.model.joints[7:]:
            self.assertTrue(joint.shortname().startswith("JointModelP"))

    def test_base_package_does_not_require_visualization(self):
        with (ROOT / "pyproject.toml").open("rb") as stream:
            project = tomllib.load(stream)["project"]
        dependencies = [str(item).lower() for item in project["dependencies"]]
        self.assertFalse(any("meshcat" in item for item in dependencies))
        self.assertFalse(any("wit-visualization" in item for item in dependencies))

if __name__ == "__main__":
    unittest.main()
