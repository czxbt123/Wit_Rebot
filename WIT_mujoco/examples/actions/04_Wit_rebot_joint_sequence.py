#!/usr/bin/env python3
"""控制已打开的MuJoCo机械臂执行YAML多点轨迹。"""

import argparse
import time
import numpy as np

from wit_mujoco.actions import JointSequence
from _common import add_connection_arguments, connect, load_config, print_state, stream_targets


def main() -> int:
    config = load_config("Wit_Rebot_joint_sequence.yaml")
    parser = argparse.ArgumentParser(description=__doc__)
    add_connection_arguments(parser)
    args = parser.parse_args()
    client, status = connect(args)
    points = np.asarray(config["products"][status["product"]]["waypoints"], dtype=float)
    trajectory = JointSequence(points, float(config["segment_duration"]))
    stream_targets(client, trajectory.duration, args.rate, lambda t: trajectory.sample(t).tolist())
    time.sleep(float(config["hold_duration"]))
    print_state(client)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
