#!/usr/bin/env python3
"""识别香蕉和开放纸盒，以 HT 自适应夹爪几何抓取并放入盒中。"""

import argparse
from pathlib import Path
import subprocess
import sys


DEMO14 = Path(__file__).with_name("14_Wit_rebot_pick_banana.py")


def choose_control_mode() -> str:
    print("请选择控制模式：")
    print("  1：POS_VEL（推荐，当前抓取定位更准）")
    print("  2：MIT（运动更柔顺）")
    while True:
        answer = input("输入 1 或 2 > ").strip().lower()
        if answer in {"1", "posvel", "pos_vel"}:
            return "posvel"
        if answer in {"2", "mit"}:
            return "mit"
        print("输入无效，请输入 1 或 2。")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--control-mode", choices=("posvel", "mit"))
    parser.add_argument("--auto-confirm", action="store_true")
    parser.add_argument("--payload", type=Path)
    parser.add_argument("--hand-eye", type=Path)
    parser.add_argument(
        "--moveit", action="store_true", help="使用 ROS2 MoveIt 规划完整抓取与放置路径"
    )
    args = parser.parse_args()

    control_mode = args.control_mode or choose_control_mode()
    print(
        "HT 自适应抓取已启用：垂直抓不增加 Z 偏移；斜抓按指爪前端跨度"
        "自动下降，并用真实指爪 STL 校验最低点。"
    )
    command = [
        sys.executable,
        str(DEMO14),
        "--live",
        "--place-in-box",
        "--control-mode",
        control_mode,
    ]
    if args.auto_confirm:
        command.append("--auto-confirm")
    if args.moveit:
        command.append("--moveit")
    if args.payload:
        command.extend(["--payload", str(args.payload.expanduser().resolve())])
    if args.hand_eye:
        command.extend(["--hand-eye", str(args.hand_eye.expanduser().resolve())])
    return subprocess.call(command, cwd=DEMO14.parents[3])


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130)
