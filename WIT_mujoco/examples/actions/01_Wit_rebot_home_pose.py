#!/usr/bin/env python3
"""控制已打开的MuJoCo机械臂平滑运动到Home姿态。"""

import argparse
import time
import numpy as np

from wit_mujoco.actions import interpolate_pose
from _common import add_connection_arguments, connect, load_config, print_state, stream_targets


def main() -> int:
    config = load_config("Wit_Rebot_home.yaml")
    parser = argparse.ArgumentParser(description=__doc__)
    add_connection_arguments(parser)
    parser.add_argument("--duration", type=float, default=float(config["duration"]))
    args = parser.parse_args()
    client, status = connect(args)
    start = np.asarray(client.state()["joints"], dtype=float)
    goal = np.asarray(config["products"][status["product"]]["joints"], dtype=float)
    stream_targets(client, args.duration, args.rate, lambda t: interpolate_pose(start, goal, t, args.duration).tolist())
    time.sleep(float(config["hold_duration"]))
    print_state(client)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
