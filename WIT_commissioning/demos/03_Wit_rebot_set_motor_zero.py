#!/usr/bin/env python3
"""Set one or all Wit_Rebot_HT motor zeros through the configured witd."""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import sys


PROJECT_ROOT = Path(__file__).resolve().parents[2]


def ensure_project_python() -> None:
    """Reuse the environment created by the Ubuntu setup on fresh machines."""
    try:
        import yaml  # noqa: F401
        return
    except ModuleNotFoundError:
        pass
    candidate = PROJECT_ROOT / "WIT_web/.venv/bin/python"
    if candidate.is_file() and Path(sys.executable).resolve() != candidate.resolve():
        os.execv(candidate, [str(candidate), str(Path(__file__).resolve()), *sys.argv[1:]])
    raise RuntimeError(
        "当前 Python 缺少 PyYAML；请先运行 WIT_web/Wit_Rebot_setup_ubuntu.sh"
    )


def main() -> int:
    try:
        ensure_project_python()
    except RuntimeError as error:
        print(f"设零 Demo 启动失败：{error}", file=sys.stderr)
        return 1
    parser = argparse.ArgumentParser(description="设置 Wit_Rebot_HT 单轴或七轴电机零位")
    parser.add_argument(
        "--joint",
        choices=(*map(str, range(1, 8)), "all"),
        help="电机编号 J1～J7；all 表示将七个电机的当前姿态一次设为零位",
    )
    parser.add_argument("--preview", action="store_true", help="只读取失能反馈和软件零偏")
    args = parser.parse_args()
    joint = args.joint
    if joint is None:
        try:
            choice = input(
                "选择设零电机（1～7 单轴，8 全部七轴，回车或 q 退出）> "
            ).strip().lower()
        except (EOFError, KeyboardInterrupt):
            return 0
        if not choice or choice == "q":
            return 0
        if choice == "8":
            choice = "all"
        if choice not in {*map(str, range(1, 8)), "all"}:
            parser.error("请选择 J1～J7，或输入 8 一次设置全部七轴")
        joint = choice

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
        # 单轴写入仍阻止软件零偏叠加。批量操作是明确的整机重新建立硬件零位，
        # 允许继续，但底层会醒目提示 YAML 软件零偏不会被自动清除。
        if not args.preview and joint != "all":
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
        if joint == "all":
            print(
                "七轴批量设零：请确保 J1～J7 均处于各自机械零位参考姿态，"
                "并固定整机。该操作不会修改 YAML 软件零偏。",
                flush=True,
            )
        else:
            print("请在整机失能并固定到机械零位参考姿态后操作。", flush=True)
        os.chdir(PROJECT_ROOT)
        os.execve(executable, command, witd_environment(executable))
    except (OSError, RuntimeError, KeyError, TypeError, ValueError) as error:
        print(f"设零 Demo 启动失败：{error}", file=sys.stderr)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
