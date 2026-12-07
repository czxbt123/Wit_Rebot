"""Run ROS2 on the real arm while mirroring commands into MuJoCo."""

import os
from importlib.machinery import SourceFileLoader


common = SourceFileLoader(
    "wit_rebot_ht_mujoco_twin_common",
    os.path.join(os.path.dirname(__file__), "simulator_moveit_common.py"),
).load_module()


def generate_launch_description():
    return common.generate_simulator_launch(backend="mujoco", shadow=True)
