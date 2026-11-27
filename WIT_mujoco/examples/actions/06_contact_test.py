#!/usr/bin/env python3
"""在已打开的MuJoCo中释放红色方块并验证工作台接触。"""

import argparse
import time

from _common import add_connection_arguments, connect, print_state


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    add_connection_arguments(parser, duration=1.5)
    parser.add_argument("--drop-height", type=float, default=0.25)
    args = parser.parse_args()
    client, _status = connect(args)
    client.reset_object("red_cube", [0.34, -0.13, args.drop_height])
    contact_detected = False
    deadline = time.monotonic() + args.duration
    while time.monotonic() < deadline:
        for pair in client.contacts()["pairs"]:
            if set(pair) == {"red_cube_geom", "task_table_top"}:
                contact_detected = True
        if contact_detected:
            break
        time.sleep(0.02)
    print_state(client)
    print("红色方块与工作台接触：" + ("检测成功" if contact_detected else "未检测到"))
    return 0 if contact_detected else 1


if __name__ == "__main__":
    raise SystemExit(main())
