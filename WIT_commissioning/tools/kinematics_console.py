#!/usr/bin/env python3
"""Interactive WIT FK/IK simulation and real-arm control launcher.

Run this file without entering joint or Cartesian targets on the command line.
The selected child program stays interactive and receives targets from stdin.
"""

from __future__ import annotations

import signal
import subprocess
import sys

from _witd_launcher import PROJECT_ROOT, active_file, commissioning_profile, find_witd


def load_console_config() -> dict:
    data = commissioning_profile()
    config = data.get("tools", {}).get("kinematics_console", {})
    if not isinstance(config, dict):
        raise RuntimeError("commissioning.yaml 中 kinematics_console 必须是映射")
    _, deployment = active_file("deployment")
    config = dict(config)
    config["deployment"] = deployment
    config["witd"] = data.get("witd")
    return config


def run_python(relative_path: str) -> int:
    path = PROJECT_ROOT / relative_path
    if not path.is_file():
        raise FileNotFoundError(path)
    return subprocess.run(
        [sys.executable, str(path)],
        cwd=PROJECT_ROOT,
        check=False,
    ).returncode


def run_real(mode: str, config: dict) -> int:
    witd = find_witd(config.get("witd"))
    defaults = config.get("real_arm_defaults", {})
    runtime = config.get("deployment", {}).get("runtime", {})
    device = str(runtime.get("device", "/dev/ttyACM0"))
    rate_hz = float(defaults.get("rate_hz", runtime.get("control_rate_hz", 200.0)))
    move_duration_s = float(defaults.get("move_duration_s", 4.0))
    settle_s = float(defaults.get("settle_s", 1.0))
    settle_timeout_s = float(defaults.get("settle_timeout_s", 8.0))
    safe_home_on_exit = bool(defaults.get("safe_home_on_exit", True))
    safe_home_velocity_limit = float(
        defaults.get("safe_home_velocity_limit_rad_s", 0.2)
    )
    joint_velocity_limits = defaults.get(
        "joint_velocity_limits_rad_s",
        [0.5, 0.5, 0.5, 1.0, 1.0, 1.0],
    )
    if not isinstance(joint_velocity_limits, list) or len(joint_velocity_limits) != 6:
        raise ValueError("joint_velocity_limits_rad_s 必须包含六个数")
    joint_velocity_limits = [float(value) for value in joint_velocity_limits]
    mit_kp = float(defaults.get("mit_kp", 2.0))
    mit_kd = float(defaults.get("mit_kd", 1.0))

    print("\n即将进入 WIT 实机交互控制：")
    print(f"  模式：{mode.upper()}，设备：{device}，控制频率：{rate_hz:g} Hz")
    print(f"  最短运动时间：{move_duration_s:g} s")
    print(f"  到位验收最长等待：{settle_timeout_s:g} s（达标会提前结束）")
    print(
        "  正常退出保护："
        + (
            f"最小jerk回零（<={safe_home_velocity_limit:g} rad/s）后失能"
            if safe_home_on_exit
            else "关闭；退出时直接失能"
        )
    )
    print(
        "  六轴速度上限："
        + ", ".join(f"J{i + 1}={value:g}" for i, value in enumerate(joint_velocity_limits))
        + " rad/s"
    )
    if mode == "mit":
        print(f"  MIT轨迹增益：Kp={mit_kp:g}，Kd={mit_kd:g}（叠加实时重力前馈）")
    print("  关节目标可覆盖URDF范围；程序会按速度上限自动延长运动时间。")
    print("  q/z/第一次Ctrl+C会先慢速回零再失能；stop或第二次Ctrl+C立即失能。")
    print("  当前没有碰撞检测，启动前必须托住机械臂并清空工作区。")

    command = [
        str(witd),
        "--kinematics-console",
        "--device",
        device,
        "--control-mode",
        mode,
        "--rate-hz",
        f"{rate_hz:g}",
        "--move-duration-s",
        f"{move_duration_s:g}",
        "--settle-s",
        f"{settle_s:g}",
        "--console-settle-timeout-s",
        f"{settle_timeout_s:g}",
        "--safe-home-velocity-limit",
        f"{safe_home_velocity_limit:g}",
        "--joint-velocity-limits",
        ",".join(f"{value:g}" for value in joint_velocity_limits),
        "--mit-kp",
        f"{mit_kp:g}",
        "--mit-kd",
        f"{mit_kd:g}",
        "--confirm-kinematics-console",
    ]
    if safe_home_on_exit:
        command.append("--safe-home-on-exit")
    # Keep Python alive while witd owns the motors. Ctrl+C is delivered to the
    # whole foreground process group, so Python must not raise
    # KeyboardInterrupt before witd finishes its controlled-exit transition.
    process = subprocess.Popen(command, cwd=PROJECT_ROOT)
    previous_sigint = signal.getsignal(signal.SIGINT)
    signal_count = 0

    def wait_for_witd(_signum: int, _frame: object) -> None:
        nonlocal signal_count
        signal_count += 1
        if signal_count == 1:
            print(
                "\n已请求安全回零，等待 witd 回零并失能……"
                if safe_home_on_exit
                else "\n已请求退出，等待 witd 失能……",
                flush=True,
            )
        else:
            print("\n已再次请求中断，等待 witd 立即失能……", flush=True)

    signal.signal(signal.SIGINT, wait_for_witd)
    try:
        return process.wait()
    finally:
        signal.signal(signal.SIGINT, previous_sigint)


def print_menu() -> None:
    print("=" * 62)
    print("  WIT 正逆运动学交互终端")
    print("=" * 62)
    print("  1  正运动学仿真：输入 J1~J6 角度（度），MeshCat 显示")
    print("  2  逆运动学仿真：输入 XYZ / XYZ+RPY，MeshCat 显示")
    print("  3  POS_VEL 实机：启动后在 WIT> 中输入关节角或末端位姿")
    print("  4  MIT 实机：启动后在 WIT> 中输入关节角或末端位姿")
    print("  仿真内按 z：关闭当前仿真并返回本菜单")
    print("  实机内输入 home：慢速回零并保持；z：回零、失能并返回本菜单")
    print("  实机内第一次 Ctrl+C：回零并失能；stop/第二次 Ctrl+C：立即失能")
    print("  q  退出")


def main() -> int:
    config = load_console_config()
    while True:
        print_menu()
        try:
            choice = input("请选择 > ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            print()
            return 0

        if choice in {"q", "quit", "exit"}:
            return 0
        if choice == "1":
            run_python("WIT_visualization/wit_visualization/meshcat/fk_viewer.py")
            continue
        if choice == "2":
            print("提示：RPY 单位为弧度；只输入 XYZ 时仅约束位置。")
            run_python("WIT_visualization/wit_visualization/meshcat/ik_viewer.py")
            continue
        if choice == "3":
            code = run_real("posvel", config)
            if code == 10:
                continue
            return code
        if choice == "4":
            code = run_real("mit", config)
            if code == 10:
                continue
            return code
        print("无效选择，请输入 1、2、3、4 或 q。\n")


if __name__ == "__main__":
    raise SystemExit(main())
