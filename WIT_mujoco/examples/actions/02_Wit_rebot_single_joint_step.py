#!/usr/bin/env python3
"""控制已打开的MuJoCo机械臂单独移动一个关节。"""

import argparse
import time
import numpy as np

from wit_mujoco.actions import interpolate_pose
from _common import add_connection_arguments, connect, print_state, stream_targets


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    add_connection_arguments(parser, duration=2.0)
    parser.add_argument("--joint", default="joint2")
    parser.add_argument("--target", type=float, help="目标角度(rad)；省略时自动选择安全方向")
    parser.add_argument("--hold", type=float, default=1.0)
    args = parser.parse_args()
    client, status = connect(args)
    if args.joint not in status["joint_names"]:
        parser.error(f"未知关节 {args.joint}；可选：{', '.join(status['joint_names'])}")
    index = status["joint_names"].index(args.joint)
    start = np.asarray(client.state()["joints"], dtype=float)
    goal = start.copy()
    low, high = status["joint_ranges"][index]
    if args.target is None:
        direction = -1.0 if start[index] - low > high - start[index] else 1.0
        goal[index] = start[index] + direction * 0.15 * max(high - low, 0.2)
    else:
        goal[index] = args.target
    if goal[index] < low or goal[index] > high:
        parser.error(f"{args.joint} 目标 {goal[index]:.4f} rad 超出范围 [{low:.4f}, {high:.4f}]")
    stream_targets(client, args.duration, args.rate, lambda t: interpolate_pose(start, goal, t, args.duration).tolist())
    time.sleep(args.hold)
    print_state(client)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
