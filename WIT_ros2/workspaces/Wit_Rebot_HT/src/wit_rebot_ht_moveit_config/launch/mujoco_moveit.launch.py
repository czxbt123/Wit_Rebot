"""Run MoveIt through witd against the MuJoCo physics backend."""

import os
from importlib.machinery import SourceFileLoader


common = SourceFileLoader(
    "wit_rebot_ht_mujoco_moveit_common",
    os.path.join(os.path.dirname(__file__), "simulator_moveit_common.py"),
).load_module()


def generate_launch_description():
    return common.generate_simulator_launch(backend="mujoco")
