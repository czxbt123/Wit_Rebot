#!/usr/bin/env python3
"""在已打开的MuJoCo中对比有无重力补偿的关节漂移。"""

import argparse
import time
import numpy as np

from _common import add_connection_arguments, connect


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    add_connection_arguments(parser, duration=2.0)
    args = parser.parse_args()
    client, _status = connect(args)

    client.reset_arm()
    client.set_control(True)
    controlled_start = np.asarray(client.state()["joints"], dtype=float)
    time.sleep(args.duration)
    controlled_end = np.asarray(client.state()["joints"], dtype=float)

    client.reset_arm()
    passive_start = np.asarray(client.state()["joints"], dtype=float)
    client.set_control(False)
    time.sleep(args.duration)
    passive_end = np.asarray(client.state()["joints"], dtype=float)
    client.reset_arm()

    print(f"有重力补偿最大关节漂移：{np.max(np.abs(controlled_end-controlled_start)):.6f} rad")
    print(f"无控制最大关节漂移：    {np.max(np.abs(passive_end-passive_start)):.6f} rad")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
