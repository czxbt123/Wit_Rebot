"""Run MoveIt through witd against the Isaac Sim physics backend."""

import os
from importlib.machinery import SourceFileLoader


common = SourceFileLoader(
    "wit_rebot_ht_isaac_moveit_common",
    os.path.join(os.path.dirname(__file__), "simulator_moveit_common.py"),
).load_module()


def generate_launch_description():
    return common.generate_simulator_launch(backend="isaac")
