#!/usr/bin/env python3
"""Run the bounded POS_VEL J2/J3/J4 endpoint calibration in C++ witd."""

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
    find_witd,
)


def _six_axis(config: dict, key: str) -> list[float]:
    values = config.get(key)
    if not isinstance(values, list) or len(values) != 6:
        raise ValueError(f"{key} 必须包含J1～J6六个数")
    return [float(value) for value in values]


def _csv(values: list[float]) -> str:
    return ",".join(f"{value:.9g}" for value in values)


def load_config() -> dict:
    commissioning = commissioning_profile()
    tuning = commissioning.get("tuning", {})
    config = tuning.get("posvel_j234_autotune", {})
    if not isinstance(config, dict):
        raise RuntimeError("commissioning.yaml 中 posvel_j234_autotune 必须是映射")
    _, deployment = active_file("deployment")
    runtime = deployment.get("runtime", {})
    if not isinstance(runtime, dict):
        raise RuntimeError("deployment.runtime 必须是映射")
    result = dict(config)
    result["target_joints_rad"] = _six_axis(result, "target_joints_rad")
    trim_motor_ids = result.get("trim_motor_ids", [2, 3, 4])
    if not isinstance(trim_motor_ids, list) or not trim_motor_ids:
        raise ValueError("trim_motor_ids 必须是非空电机编号列表")
    result["trim_motor_ids"] = [int(value) for value in trim_motor_ids]
    for key in ("initial_start_trim_rad", "initial_target_trim_rad"):
        if key in result:
            result[key] = _six_axis(result, key)
    result["device"] = str(runtime.get("device", "/dev/ttyACM0"))
    result["baud"] = int(runtime.get("baud", 921600))
    result["witd"] = commissioning.get("witd")
    return result


def command(config: dict, confirm: bool) -> list[str]:
    result = [
        str(find_witd(config.get("witd"))),
        "--kinematics-test",
        "--device", str(config["device"]),
        "--baud", str(config["baud"]),
        "--control-mode", "posvel",
        "--rate-hz", str(config.get("rate_hz", 200)),
        "--zero-cycle-start",
        "--joint-target", _csv(config["target_joints_rad"]),
        "--repeat-cycles", str(config.get("rounds", 4)),
        "--move-duration-s", str(config.get("move_duration_s", 4.0)),
        "--settle-s", str(config.get("settle_duration_s", 3.0)),
        "--velocity-limit", str(config.get("velocity_limit_rad_s", 0.2)),
        "--max-joint-step", str(config.get("max_joint_step_rad", 0.3)),
        "--posvel-endpoint-trim",
        "--posvel-endpoint-trim-gain",
        str(config.get("endpoint_learning_gain", 0.8)),
        "--posvel-endpoint-trim-limit", str(config.get("trim_limit_rad", 0.03)),
        "--posvel-trim-motors",
        ",".join(str(value) for value in config["trim_motor_ids"]),
        "--exit-policy", "home",
        "--safe-home-velocity-limit",
        str(config.get("safe_home_velocity_limit_rad_s", 0.5)),
    ]
    if "initial_start_trim_rad" in config:
        result.extend([
            "--posvel-start-trim", _csv(config["initial_start_trim_rad"]),
        ])
    if "initial_target_trim_rad" in config:
        result.extend([
            "--posvel-target-trim", _csv(config["initial_target_trim_rad"]),
        ])
    if confirm:
        result.append("--confirm-kinematics-test")
    return result


def run_hardware(command_line: list[str]) -> int:
    process = subprocess.Popen(command_line, cwd=PROJECT_ROOT)
    previous_sigint = signal.getsignal(signal.SIGINT)
    signal_count = 0

    def wait_for_cpp(_signum: int, _frame: object) -> None:
        nonlocal signal_count
        signal_count += 1
        if signal_count == 1:
            print("\n已请求安全回零，等待witd回零并失能……", flush=True)
        else:
            print("\n第二次中断：请求立即失能……", flush=True)

    signal.signal(signal.SIGINT, wait_for_cpp)
    try:
        return process.wait()
    finally:
        signal.signal(signal.SIGINT, previous_sigint)


def main() -> int:
    config = load_config()
    print("=" * 64)
    print("  WIT POS_VEL J2/J3/J4 有界端点修正测试")
    print("=" * 64)
    print(f"  频率：{float(config.get('rate_hz', 200)):g} Hz")
    print(f"  往返轮数：{int(config.get('rounds', 4))}")
    print(
        "  逐轮修正："
        f"gain={float(config.get('endpoint_learning_gain', 0.8)):g}，"
        f"limit={float(config.get('trim_limit_rad', 0.03)):g} rad"
    )
    print("  修正只存在于当前witd进程，不修改或保存电机内部参数。")
    if "initial_target_trim_rad" in config:
        print("  已载入上一轮A点收敛值，将从已验证区域继续。")
    print("  正常结束和第一次Ctrl+C均会慢速回零并失能。")
    print("\n正在执行失能预览……")
    preview = subprocess.run(command(config, False), cwd=PROJECT_ROOT, check=False)
    if preview.returncode != 0:
        return preview.returncode
    answer = input(
        "\n确认工作区清空、机械臂已托住并准备断电后，按回车开始；q取消 > "
    ).strip().lower()
    if answer in {"q", "quit", "exit"}:
        print("已取消，未使能电机。")
        return 0
    if answer:
        print("未识别输入，已取消；启动时请直接按回车。")
        return 0
    return run_hardware(command(config, True))


if __name__ == "__main__":
    raise SystemExit(main())
