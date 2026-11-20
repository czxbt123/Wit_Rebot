#!/usr/bin/env python3
"""Interactive launcher for the C++ full-arm gravity controller.

Python owns only the menu and configuration. The real-time loop, hardware,
safety supervision and motor lifecycle remain exclusively in C++ witd.
"""

from __future__ import annotations

import signal
import subprocess
import sys
from pathlib import Path
from urllib.parse import urlsplit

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


def load_config() -> dict:
    commissioning = commissioning_profile()
    console = commissioning.get("console", {})
    config = (
        console.get("gravity_console", {})
        if isinstance(console, dict)
        else {}
    )
    if not isinstance(config, dict):
        raise RuntimeError("commissioning.yaml 中 gravity_console 必须是映射")
    _, deployment = active_file("deployment")
    _, gravity = active_controller("gravity")
    result = dict(config)
    result["deployment"] = deployment
    result["gravity"] = gravity
    result["witd"] = commissioning.get("witd")
    result["runtime_url"] = commissioning.get(
        "runtime_url", "http://127.0.0.1:8765"
    )
    scales = gravity.get("tau_scale")
    limits = gravity.get("torque_limit_nm")
    if not isinstance(scales, list) or len(scales) != 6:
        raise RuntimeError("gravity.yaml 的 tau_scale 必须包含 J1～J6 六个值")
    if not isinstance(limits, list) or len(limits) != 6:
        raise RuntimeError("gravity.yaml 的 torque_limit_nm 必须包含 J1～J6 六个值")
    return result


def parse_motors(text: str) -> list[int]:
    try:
        motors = [int(item.strip()) for item in text.split(",") if item.strip()]
    except ValueError as exc:
        raise ValueError("关节编号必须使用逗号分隔，例如 3,4") from exc
    if not motors:
        raise ValueError("至少选择一个关节")
    if len(set(motors)) != len(motors) or any(motor < 1 or motor > 6 for motor in motors):
        raise ValueError("只能选择不重复的 J1～J6")
    return motors


def build_command(
    config: dict,
    motors: list[int],
    csv_enabled: bool = False,
) -> list[str]:
    runtime = config.get("deployment", {}).get("runtime", {})
    device = str(runtime.get("device", "/dev/ttyACM0"))
    baud = int(runtime.get("baud", 921600))
    rate_hz = float(runtime.get("control_rate_hz", 200.0))
    duration_s = float(config.get("duration_s", 0.0))
    exit_policy = str(config.get("exit_policy", "home"))
    if exit_policy not in {"home", "disable"}:
        raise RuntimeError("gravity_console.exit_policy 必须是 home 或 disable")
    safe_home_velocity = float(
        config.get("safe_home_velocity_limit_rad_s", 0.5)
    )
    command = [
        str(find_witd(config.get("witd"))),
        "--gravity-test",
        "--device", device,
        "--baud", str(baud),
        "--motors", ",".join(str(motor) for motor in motors),
        "--rate-hz", f"{rate_hz:g}",
        "--duration-s", f"{duration_s:g}",
        "--exit-policy", exit_policy,
        "--safe-home-velocity-limit", f"{safe_home_velocity:g}",
        "--confirm-supported",
    ]
    if csv_enabled:
        command.append("--csv")
    if bool(config.get("read_only_rpc", False)):
        endpoint = urlsplit(str(config["runtime_url"]))
        if endpoint.hostname not in {"127.0.0.1", "localhost"}:
            raise RuntimeError("重力补偿只读RPC必须使用localhost")
        command.extend(
            [
                "--read-only-rpc",
                "--rpc-host", endpoint.hostname,
                "--rpc-port", str(endpoint.port or 8765),
            ]
        )
    return command


def print_plan(config: dict, motors: list[int], csv_enabled: bool) -> None:
    runtime = config["deployment"]["runtime"]
    gravity = config["gravity"]
    scales = gravity.get("tau_scale", [])
    limits = gravity.get("torque_limit_nm", [])
    print("\n即将启动 C++ 重力补偿：")
    print(f"  关节：{', '.join(f'J{motor}' for motor in motors)}")
    print(
        f"  设备：{runtime['device']}，"
        f"控制频率：{float(runtime['control_rate_hz']):g} Hz"
    )
    print(f"  CSV记录：{'开启' if csv_enabled else '关闭（正常运行推荐）'}")
    if bool(config.get("read_only_rpc", False)):
        print(
            f"  标定只读接口：{config['runtime_url']} "
            "（仅HELLO/SNAPSHOT，不能控制电机）"
        )
    exit_policy = str(config.get("exit_policy", "home"))
    if exit_policy == "home":
        velocity = float(config.get("safe_home_velocity_limit_rad_s", 0.5))
        print(
            f"  退出策略：q/首次 Ctrl+C 后以 <={velocity:g} rad/s 平滑回零，"
            "随后失能"
        )
        print("  再按一次 Ctrl+C：跳过回零并立即失能")
    else:
        print("  退出策略：立即失能（不回零）")
    duration_s = float(config.get("duration_s", 0))
    print(
        "  时长：无限，按 q 或 Ctrl+C 执行退出策略"
        if not duration_s
        else f"  时长：{duration_s:g} s"
    )
    for motor in motors:
        scale = float(scales[motor - 1]) * 100.0
        limit = float(limits[motor - 1])
        print(f"  J{motor}: 重力比例={scale:.1f}%，力矩上限={limit:g} N·m")
    rate_hz = float(runtime["control_rate_hz"])
    print(
        f"  Python 仅负责启动；{rate_hz:g} Hz 控制、反馈、安全和失能全部由 witd 执行。"
    )
    print("  启动前必须托住机械臂、清空工作区并准备硬件断电。")
    print("  如果 Web 的 witd --serve 正在运行，请先停止它以释放串口和8765端口。")


def choose_csv(default_enabled: bool) -> bool | None:
    default_hint = "Y/n" if default_enabled else "y/N"
    answer = input(f"是否记录调试 CSV？[{default_hint}] > ").strip().lower()
    if answer in {"q", "quit", "exit"}:
        return None
    if not answer:
        return default_enabled
    if answer in {"y", "yes", "1", "on"}:
        return True
    if answer in {"n", "no", "0", "off"}:
        return False
    print("未识别输入，已取消；请输入 y、n 或直接按回车。")
    return None


def choose_motors(default_motors: list[int]) -> list[int] | None:
    while True:
        print("\nWIT 重力补偿启动器")
        print("  1  整机 J1～J6 重力补偿")
        print("  2  选择部分关节测试")
        print("  q  退出")
        choice = input("请选择 > ").strip().lower()
        if choice in {"q", "quit", "exit"}:
            return None
        if choice == "1":
            return default_motors
        if choice == "2":
            try:
                return parse_motors(input("输入关节编号，例如 3,4 > ").strip())
            except ValueError as exc:
                print(f"输入错误：{exc}")
                continue
        print("无效选择，请输入 1、2 或 q。")


def main() -> int:
    config = load_config()
    default_motors = parse_motors(
        ",".join(
            str(value)
            for value in config.get("default_motors", [1, 2, 3, 4, 5, 6])
        )
    )
    motors = choose_motors(default_motors)
    if motors is None:
        return 0
    csv_enabled = choose_csv(bool(config.get("csv_default", False)))
    if csv_enabled is None:
        print("已取消，未访问硬件。")
        return 0
    print_plan(config, motors, csv_enabled)
    confirmation = input("确认已托住机械臂，按回车启动（输入 q 取消）> ").strip().lower()
    if confirmation in {"q", "quit", "exit"}:
        print("已取消，未访问硬件。")
        return 0
    if confirmation:
        print("未识别输入，已取消；启动时请直接按回车。")
        return 0
    process = subprocess.Popen(
        build_command(config, motors, csv_enabled),
        cwd=PROJECT_ROOT,
    )
    previous_sigint = signal.getsignal(signal.SIGINT)

    def wait_for_witd(_signum: int, _frame: object) -> None:
        # The foreground process group delivers Ctrl+C to both Python and
        # witd. Do not raise KeyboardInterrupt here: witd owns the motors and
        # must finish its controlled-exit state machine. A second Ctrl+C is
        # also handled by witd as immediate disable.
        print("\n已请求退出，等待 witd 执行保护流程……", flush=True)

    signal.signal(signal.SIGINT, wait_for_witd)
    try:
        return process.wait()
    finally:
        signal.signal(signal.SIGINT, previous_sigint)


if __name__ == "__main__":
    raise SystemExit(main())
