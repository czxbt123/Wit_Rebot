#!/usr/bin/env python3
"""控制已打开的MuJoCo机械臂执行单关节正弦运动。"""

import argparse
import numpy as np

from wit_mujoco.actions import interpolate_pose, sine_pose
from _common import add_connection_arguments, connect, load_config, print_state, stream_targets


def main() -> int:
    config = load_config("Wit_Rebot_sine.yaml")
    parser = argparse.ArgumentParser(description=__doc__)
    add_connection_arguments(parser, duration=float(config["duration"]))
    parser.add_argument("--joint", default=config["joint"])
    parser.add_argument("--center", type=float, help="正弦中心角度(rad)；省略时使用当前角度")
    parser.add_argument("--amplitude", type=float, default=float(config["amplitude"]))
    parser.add_argument("--frequency", type=float, default=float(config["frequency"]))
    parser.add_argument("--settle-duration", type=float, default=1.5, help="移动到中心角度的时间(s)")
    args = parser.parse_args()
    client, status = connect(args)
    if args.joint not in status["joint_names"]:
        parser.error(f"未知关节 {args.joint}；可选：{', '.join(status['joint_names'])}")
    index = status["joint_names"].index(args.joint)
    start = np.asarray(client.state()["joints"], dtype=float)
    center = start.copy()
    if args.center is not None:
        center[index] = args.center
    low, high = status["joint_ranges"][index]
    amplitude = abs(args.amplitude)
    if center[index] - amplitude < low or center[index] + amplitude > high:
        parser.error(
            f"{args.joint} 正弦范围 [{center[index]-amplitude:.4f}, "
            f"{center[index]+amplitude:.4f}] 超出关节范围 [{low:.4f}, {high:.4f}]"
        )
    if not np.allclose(start, center):
        stream_targets(
            client,
            args.settle_duration,
            args.rate,
            lambda t: interpolate_pose(start, center, t, args.settle_duration).tolist(),
        )
    stream_targets(
        client,
        args.duration,
        args.rate,
        lambda t: sine_pose(center, index, t, amplitude, args.frequency).tolist(),
    )
    client.set_target(center.tolist())
    print_state(client)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
