#!/usr/bin/env python3
"""Set one Wit_Rebot_HT arm motor's zero through the configured witd."""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import sys


PROJECT_ROOT = Path(__file__).resolve().parents[2]


def main() -> int:
    parser = argparse.ArgumentParser(description="设置 Wit_Rebot_HT 单轴电机零位")
    parser.add_argument("--joint", type=int, choices=range(1, 7), help="关节编号 J1～J6")
    parser.add_argument("--preview", action="store_true", help="只读取失能反馈和软件零偏")
    args = parser.parse_args()
    joint = args.joint
    if joint is None:
        try:
            choice = input("选择设零关节（1～6，回车或 q 退出）> ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            return 0
        if not choice or choice == "q":
            return 0
        if choice not in {"1", "2", "3", "4", "5", "6"}:
            parser.error("请选择 J1～J6 中的一个关节编号")
        joint = int(choice)

    sys.path.insert(0, str(PROJECT_ROOT))
    try:
        from WIT_commissioning.common.witd_launcher import (
            active_file,
            verify_witd,
            witd_environment,
        )

        runtime = active_file("deployment")[1]["runtime"]
        transport = runtime["transport"]
        if transport["type"] != "high_torque_sdk_serial":
            raise RuntimeError("请在 configs/active.yaml 选用 Wit_Rebot_HT 配置")
        # YAML 与 C++ 构建中的标定都须允许设零，避免重置后叠加旧的软件零偏。
        if not args.preview:
            calibration = active_file("calibration")[1]
            offset = float(calibration["joints"][f"joint{joint}"]["zero_offset_rad"])
            if offset != 0.0:
                raise RuntimeError(
                    f"J{joint} 使用软件零偏 {offset:g} rad，请先核对零位标定。"
                    "可加 --preview 查看当前反馈。"
                )

        executable = verify_witd(runtime["executable"])
        command = [
            str(executable), "--set-motor-zero", str(joint),
            "--backend", "high_torque", "--transport", transport["type"],
            "--device", runtime["device"], "--baud", str(runtime["baud"]),
            "--vendor-config", str(PROJECT_ROOT / transport["vendor_config"]),
        ]
        if args.preview:
            command.append("--zero-preview")
        print("请在整机失能并固定到机械零位参考姿态后操作。", flush=True)
        os.chdir(PROJECT_ROOT)
        os.execve(executable, command, witd_environment(executable))
    except ModuleNotFoundError as error:
        if error.name != "yaml":
            raise
        print("请先运行 conda activate wit-rebot。", file=sys.stderr)
    except (OSError, RuntimeError, KeyError, TypeError, ValueError) as error:
        print(f"设零 Demo 启动失败：{error}", file=sys.stderr)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
