#!/usr/bin/env python3
"""Launch the bounded 200 Hz J4 MIT autotune implemented in C++."""

from __future__ import annotations

import signal
import subprocess
import sys
from pathlib import Path

_REPOSITORY_ROOT = Path(__file__).resolve().parents[2]
if str(_REPOSITORY_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPOSITORY_ROOT))

from WIT_commissioning.common.witd_launcher import (
    PROJECT_ROOT,
    active_file,
    commissioning_profile,
)


def load_config() -> dict:
    data = commissioning_profile()
    config = data.get("tuning", {}).get("mit_j4_autotune", {})
    if not isinstance(config, dict):
        raise RuntimeError("commissioning.yaml 中 mit_j4_autotune 必须是映射")
    _, deployment = active_file("deployment")
    runtime = deployment.get("runtime", {})
    if not isinstance(runtime, dict):
        raise RuntimeError("deployment.runtime 必须是映射")
    result = dict(config)
    result["device"] = str(runtime.get("device", "/dev/ttyACM0"))
    result["baud"] = int(runtime.get("baud", 921600))
    return result


def find_tuner() -> Path:
    candidates = (
        PROJECT_ROOT / "build/cpp-pinocchio-fresh/WIT_commissioning/wit_mit_j4_tuner",
        PROJECT_ROOT / "build/cpp-default/WIT_commissioning/wit_mit_j4_tuner",
    )
    for candidate in candidates:
        if candidate.is_file():
            return candidate
    checked = "\n".join(f"  - {path}" for path in candidates)
    raise FileNotFoundError("没有找到 wit_mit_j4_tuner，检查过：\n" + checked)


def command(config: dict, confirm: bool) -> list[str]:
    bounds = config.get("bounds", {})
    if not isinstance(bounds, dict):
        raise ValueError("mit_j4_autotune.bounds 必须是映射")
    result = [
        str(find_tuner()),
        "--device", str(config["device"]),
        "--baud", str(config["baud"]),
        "--rate-hz", str(config.get("rate_hz", 200)),
        "--target-a", str(config.get("target_a_rad", -0.1)),
        "--target-b", str(config.get("target_b_rad", -0.4)),
        "--rounds", str(config.get("rounds", 8)),
        "--move-duration-s", str(config.get("move_duration_s", 6.0)),
        "--settle-s", str(config.get("settle_duration_s", 1.0)),
        "--kp", str(config.get("initial_kp", 18.0)),
        "--kd", str(config.get("initial_kd", 2.0)),
        "--tau-scale", str(config.get("initial_tau_scale", 0.80)),
        "--j4-bias", str(config.get("initial_j4_bias_nm", -0.196)),
        "--return-bias", str(config.get("initial_return_bias_nm", 0.0)),
        "--kp-min", str(bounds.get("kp_min", 8.0)),
        "--kp-max", str(bounds.get("kp_max", 20.0)),
        "--kd-min", str(bounds.get("kd_min", 0.5)),
        "--kd-max", str(bounds.get("kd_max", 3.0)),
        "--tau-scale-min", str(bounds.get("tau_scale_min", 0.60)),
        "--tau-scale-max", str(bounds.get("tau_scale_max", 1.05)),
        "--bias-min", str(bounds.get("j4_bias_min_nm", -0.50)),
        "--bias-max", str(bounds.get("j4_bias_max_nm", 0.0)),
    ]
    if confirm:
        result.append("--confirm-j4-mit-autotune")
    return result


def run_hardware(command_line: list[str]) -> int:
    process = subprocess.Popen(command_line, cwd=PROJECT_ROOT)
    previous_sigint = signal.getsignal(signal.SIGINT)
    signal_count = 0

    def wait_for_cpp(_signum: int, _frame: object) -> None:
        nonlocal signal_count
        signal_count += 1
        if signal_count == 1:
            print("\n已请求停止往复，等待 C++ 返回启动姿态并失能……", flush=True)
        else:
            print("\n已再次请求中断，等待 C++ 立即失能……", flush=True)

    # Ctrl+C reaches the whole foreground process group. Keep Python alive so
    # the C++ hardware owner can finish its controlled-exit transition.
    signal.signal(signal.SIGINT, wait_for_cpp)
    try:
        return process.wait()
    finally:
        signal.signal(signal.SIGINT, previous_sigint)


def main() -> int:
    config = load_config()
    print("=" * 66)
    print("  WIT J4 MIT 自动调参（C++ 200 Hz）")
    print("=" * 66)
    print("  J1/J2/J3/J5/J6：POS_VEL 保持启动位置")
    print("  J4：MIT + Pinocchio 动态重力 TFF")
    print(
        f"  往复目标：{config.get('target_a_rad', -0.1):g} ↔ "
        f"{config.get('target_b_rad', -0.4):g} rad"
    )
    print(f"  频率：{config.get('rate_hz', 200):g} Hz")
    print(f"  最大轮数：{config.get('rounds', 8)}")
    print("  每轮结束自动分析误差、过冲、振荡、速度、力矩和动态重力。")
    print("  正常结束返回启动姿态并失能；故障立即失能。")
    print("  第一次 Ctrl+C 返回启动姿态；第二次 Ctrl+C 立即失能。")
    print("\n正在执行失能预览……")
    preview = subprocess.run(command(config, False), cwd=PROJECT_ROOT, check=False)
    if preview.returncode != 0:
        return preview.returncode

    input("\n托住机械臂、清空工作区并准备急停后，按回车开始；Ctrl+C取消 > ")
    return run_hardware(command(config, True))


if __name__ == "__main__":
    raise SystemExit(main())
