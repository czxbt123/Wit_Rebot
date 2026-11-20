#!/usr/bin/env python3
"""Run a bounded full-arm MIT or POS_VEL A/B endpoint trim test."""

from __future__ import annotations

import argparse
import signal
import subprocess
import sys
from pathlib import Path

_REPOSITORY_ROOT = Path(__file__).resolve().parents[2]
if str(_REPOSITORY_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPOSITORY_ROOT))

from WIT_commissioning.common.witd_launcher import (
    PROJECT_ROOT,
    active_controller,
    active_file,
    commissioning_profile,
    find_witd,
)


def _six_axis(config: dict, key: str) -> list[float]:
    values = config.get(key)
    if not isinstance(values, list) or len(values) != 6:
        raise ValueError(f"{key} 必须包含J1～J6六个数")
    return [float(value) for value in values]


def load_config(control_mode: str) -> dict:
    commissioning = commissioning_profile()
    tuning = commissioning.get("tuning", {})
    profile_name = (
        "full_arm_two_pose_autotune"
        if control_mode == "mit"
        else "full_arm_posvel_two_pose_autotune"
    )
    config = tuning.get(profile_name, {})
    if not isinstance(config, dict):
        raise RuntimeError(f"commissioning.yaml 中 {profile_name} 必须是映射")
    _, deployment = active_file("deployment")
    runtime = deployment.get("runtime", {})
    if not isinstance(runtime, dict):
        raise RuntimeError("deployment.runtime 必须是映射")
    result = dict(config)
    result["device"] = str(runtime.get("device", "/dev/ttyACM0"))
    result["baud"] = int(runtime.get("baud", 921600))
    result["witd"] = commissioning.get("witd")
    for key in ("start_joints_rad", "waypoint_joints_rad", "target_joints_rad"):
        result[key] = _six_axis(result, key)
    if control_mode == "mit":
        _, mit = active_controller("mit")
        result["mit"] = mit
        for key in (
            "kp",
            "kd",
            "tau_scale",
            "negative_direction_bias_nm",
            "positive_direction_bias_nm",
        ):
            result[key] = _six_axis(mit, key)
    else:
        result["joint_velocity_limits_rad_s"] = _six_axis(
            result, "joint_velocity_limits_rad_s"
        )
    for key in ("initial_start_trim_rad", "initial_target_trim_rad"):
        if key in result:
            result[key] = _six_axis(result, key)
    result["control_mode"] = control_mode
    return result


def _csv(values: list[float]) -> str:
    return ",".join(f"{value:.9g}" for value in values)


def command(config: dict, confirm: bool) -> list[str]:
    control_mode = str(config["control_mode"])
    result = [
        str(find_witd(config.get("witd"))),
        "--kinematics-test",
        "--device", str(config["device"]),
        "--baud", str(config["baud"]),
        "--control-mode", control_mode,
        "--rate-hz", str(config.get("rate_hz", 200)),
        "--cycle-start-joints", _csv(config["start_joints_rad"]),
        "--cycle-waypoint-joints", _csv(config["waypoint_joints_rad"]),
        "--joint-target", _csv(config["target_joints_rad"]),
        "--repeat-cycles", str(config.get("rounds", 6)),
        "--move-duration-s", str(config.get("move_duration_s", 4.0)),
        "--settle-s", str(config.get("settle_duration_s", 3.0)),
        "--max-joint-step", str(config.get("max_segment_step_rad", 0.8)),
        "--exit-policy", "home",
        "--safe-home-velocity-limit",
        str(config.get("safe_home_velocity_limit_rad_s", 0.5)),
    ]
    if control_mode == "mit":
        result.extend([
            "--velocity-limit", str(config.get("velocity_limit_rad_s", 0.2)),
            "--mit-kp-list", _csv(config["kp"]),
            "--mit-kd-list", _csv(config["kd"]),
            "--mit-tau-scales", _csv(config["tau_scale"]),
            "--mit-negative-direction-biases",
            _csv(config["negative_direction_bias_nm"]),
            "--mit-positive-direction-biases",
            _csv(config["positive_direction_bias_nm"]),
            "--mit-direction-velocity-deadband",
            str(config["mit"]["direction_velocity_deadband_rad_s"]),
            "--mit-direction-bias-ramp",
            str(config["mit"]["bias_ramp_nm_per_s"]),
            "--mit-endpoint-trim",
            "--mit-endpoint-trim-gain",
            str(config.get("endpoint_learning_gain", 0.8)),
            "--mit-endpoint-trim-limit",
            str(config.get("trim_limit_rad", 0.08)),
            "--mit-endpoint-fine-trim-rate",
            str(config.get("fine_trim_rate_per_s", 0.0)),
            "--mit-endpoint-fine-trim-delay-s",
            str(config.get("fine_trim_delay_s", 0.5)),
        ])
        trim_prefix = "--mit"
    else:
        motor_ids = config.get("trim_motor_ids", [2, 3, 4])
        if not isinstance(motor_ids, list) or not motor_ids:
            raise ValueError("trim_motor_ids 必须是非空列表")
        result.extend([
            "--joint-velocity-limits",
            _csv(config["joint_velocity_limits_rad_s"]),
            "--posvel-endpoint-trim",
            "--posvel-endpoint-trim-gain",
            str(config.get("endpoint_learning_gain", 0.8)),
            "--posvel-endpoint-trim-limit",
            str(config.get("trim_limit_rad", 0.05)),
            "--posvel-endpoint-trim-deadband",
            str(config.get("trim_deadband_rad", 0.0)),
            "--posvel-trim-motors",
            ",".join(str(int(motor_id)) for motor_id in motor_ids),
        ])
        trim_prefix = "--posvel"

    if "initial_start_trim_rad" in config:
        result.extend([
            f"{trim_prefix}-start-trim", _csv(config["initial_start_trim_rad"]),
        ])
    if "initial_target_trim_rad" in config:
        result.extend([
            f"{trim_prefix}-target-trim", _csv(config["initial_target_trim_rad"]),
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


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="WIT整机两点自动修正测试")
    parser.add_argument(
        "--control-mode",
        choices=("mit", "posvel"),
        default="mit",
        help="控制方式；默认mit，POS_VEL使用posvel",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    config = load_config(args.control_mode)
    mode_label = "MIT" if args.control_mode == "mit" else "POS_VEL"
    print("=" * 68)
    print(f"  WIT整机{mode_label}两点自动修正测试")
    print("=" * 68)
    print(f"  频率：{float(config.get('rate_hz', 200)):g} Hz")
    print(f"  最大轮数：{int(config.get('rounds', 6))}")
    print(
        "  端点逐轮学习："
        f"gain={float(config.get('endpoint_learning_gain', 0.8)):g}，"
        f"limit={float(config.get('trim_limit_rad', 0.08)):g} rad"
    )
    if args.control_mode == "mit":
        fine_trim_rate = float(config.get("fine_trim_rate_per_s", 0.0))
        if fine_trim_rate > 0.0:
            print(
                "  实验性端点积分："
                f"rate={fine_trim_rate:g}/s，"
                f"delay={float(config.get('fine_trim_delay_s', 0.5)):g} s"
            )
        else:
            print("  实验性端点积分：关闭（避免量化与静摩擦导致过调）")
    else:
        print(
            "  POS_VEL修正轴："
            + ", ".join(f"J{int(value)}" for value in config["trim_motor_ids"])
        )
        print(
            "  POS_VEL学习死区："
            f"{float(config.get('trim_deadband_rad', 0.0)):g} rad"
        )
    print("  每轮：A→中间点→B→中间点→A；运动段平滑插值端点修正量。")
    print("  修正仅存在于本次主机进程，不写入电机Flash。")
    if "initial_start_trim_rad" in config or "initial_target_trim_rad" in config:
        print("  已载入上一轮A/B端点学习值，将从已收敛区域继续。")
    print("  正常结束安全回零并失能；第一次Ctrl+C同样安全回零。")
    print("\n正在执行失能预览……")
    preview = subprocess.run(command(config, False), cwd=PROJECT_ROOT, check=False)
    if preview.returncode != 0:
        return preview.returncode
    answer = input(
        "\n确认线束和工作区安全、托住机械臂并准备断电后，按回车开始；q取消 > "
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
