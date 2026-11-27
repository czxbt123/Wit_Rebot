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
    active_payload,
    commissioning_profile,
    find_witd,
    payload_arguments,
    witd_environment,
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
    _, gravity_lock = active_controller("gravity_lock")
    payload_path, payload = active_payload()
    result = dict(config)
    result["deployment"] = deployment
    result["gravity"] = gravity
    result["gravity_lock"] = gravity_lock
    result["payload"] = payload
    result["payload_path"] = payload_path
    runtime = deployment.get("runtime", {})
    if not isinstance(runtime, dict):
        raise RuntimeError("deployment.runtime 必须是映射")
    # 二进制内含编译期机器人profile，必须跟随当前deployment。
    result["witd"] = runtime.get("executable", commissioning.get("witd"))
    result["runtime_url"] = commissioning.get(
        "runtime_url", "http://127.0.0.1:8765"
    )
    scales = gravity.get("tau_scale")
    limits = gravity.get("torque_limit_nm")
    kp = gravity.get("kp")
    kd = gravity.get("kd")
    if not isinstance(scales, list) or len(scales) != 6:
        raise RuntimeError("gravity.yaml 的 tau_scale 必须包含 J1～J6 六个值")
    if not isinstance(limits, list) or len(limits) != 6:
        raise RuntimeError("gravity.yaml 的 torque_limit_nm 必须包含 J1～J6 六个值")
    if not isinstance(kp, list) or len(kp) != 6:
        raise RuntimeError("gravity.yaml 的 kp 必须包含 J1～J6 六个值")
    if not isinstance(kd, list) or len(kd) != 6:
        raise RuntimeError("gravity.yaml 的 kd 必须包含 J1～J6 六个值")
    lock_kp = gravity_lock.get("kp")
    lock_kd = gravity_lock.get("kd")
    braking_kd = gravity_lock.get("braking_kd")
    lock_ki = gravity_lock.get("ki")
    lock_integral_limits = gravity_lock.get("integral_limit_nm")
    lock_bias_preload_scales = gravity_lock.get(
        "integral_bias_preload_scale"
    )
    lock_joint_relock_speeds = gravity_lock.get(
        "joint_relock_speed_limit_rad_s"
    )
    pd_execution = gravity_lock.get("pd_execution")
    if gravity_lock.get("controller") != "gravity_velocity_lock":
        raise RuntimeError(
            "gravity_lock.yaml 的 controller 必须为 gravity_velocity_lock"
        )
    for name, values in (
        ("kp", lock_kp),
        ("kd", lock_kd),
        ("braking_kd", braking_kd),
        ("ki", lock_ki),
        ("integral_limit_nm", lock_integral_limits),
        ("integral_bias_preload_scale", lock_bias_preload_scales),
        ("joint_relock_speed_limit_rad_s", lock_joint_relock_speeds),
    ):
        if not isinstance(values, list) or len(values) != 6:
            raise RuntimeError(
                f"gravity_lock.yaml 的 {name} 必须包含 J1～J6 六个值"
            )
    if pd_execution not in {"host_side", "drive_side"}:
        raise RuntimeError(
            "gravity_lock.yaml 的 pd_execution 必须是 host_side 或 drive_side"
        )
    for name in (
        "braking_settle_duration_s",
        "braking_max_duration_s",
    ):
        if not isinstance(gravity_lock.get(name), (int, float)):
            raise RuntimeError(f"gravity_lock.yaml 缺少数值参数 {name}")
    if bool(gravity_lock.get("external_contact_detection_enabled", False)):
        for name in (
            "external_contact_torque_threshold_nm",
            "external_contact_bias_limit_nm",
        ):
            values = gravity_lock.get(name)
            if not isinstance(values, list) or len(values) != 6:
                raise RuntimeError(
                    f"gravity_lock.yaml 的 {name} 必须包含 J1～J6 六个值"
                )
        for name in (
            "external_contact_release_ratio",
            "external_contact_on_duration_s",
            "external_contact_off_duration_s",
            "external_contact_residual_filter_time_constant_s",
            "external_contact_acceleration_filter_time_constant_s",
            "external_contact_bias_adaptation_time_constant_s",
        ):
            if not isinstance(gravity_lock.get(name), (int, float)):
                raise RuntimeError(f"gravity_lock.yaml 缺少数值参数 {name}")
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
    gravity_mode: str,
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
        "--gravity-mode", gravity_mode,
        "--exit-policy", exit_policy,
        "--safe-home-velocity-limit", f"{safe_home_velocity:g}",
        "--confirm-supported",
    ]
    if gravity_mode == "velocity_lock":
        gravity_lock = config["gravity_lock"]
        command.extend(
            [
                "--gravity-lock-kp",
                ",".join(str(value) for value in gravity_lock["kp"]),
                "--gravity-lock-kd",
                ",".join(str(value) for value in gravity_lock["kd"]),
                "--gravity-lock-braking-kd",
                ",".join(
                    str(value) for value in gravity_lock["braking_kd"]
                ),
                "--gravity-lock-braking-settle-s",
                str(gravity_lock["braking_settle_duration_s"]),
                "--gravity-lock-braking-max-s",
                str(gravity_lock["braking_max_duration_s"]),
                "--gravity-lock-ki",
                ",".join(str(value) for value in gravity_lock["ki"]),
                "--gravity-lock-integral-limits",
                ",".join(
                    str(value) for value in gravity_lock["integral_limit_nm"]
                ),
                "--gravity-lock-bias-preload-scales",
                ",".join(
                    str(value)
                    for value in gravity_lock[
                        "integral_bias_preload_scale"
                    ]
                ),
                "--gravity-lock-joint-relock-speeds",
                ",".join(
                    str(value)
                    for value in gravity_lock[
                        "joint_relock_speed_limit_rad_s"
                    ]
                ),
                "--gravity-lock-linear-release",
                str(gravity_lock["linear_release_threshold_m_s"]),
                "--gravity-lock-angular-release",
                str(gravity_lock["angular_release_threshold_rad_s"]),
                "--gravity-lock-linear-relock",
                str(gravity_lock["linear_relock_threshold_m_s"]),
                "--gravity-lock-angular-relock",
                str(gravity_lock["angular_relock_threshold_rad_s"]),
                "--gravity-lock-settle-s",
                str(gravity_lock["relock_settle_duration_s"]),
                "--gravity-lock-filter-tau-s",
                str(gravity_lock["velocity_filter_time_constant_s"]),
                "--gravity-lock-startup-s",
                str(gravity_lock["startup_settle_duration_s"]),
                "--gravity-lock-max-follow-s",
                str(gravity_lock["max_follow_duration_s"]),
                "--gravity-lock-minimum-hold-s",
                str(gravity_lock["minimum_hold_duration_s"]),
                "--gravity-lock-pd-execution",
                str(gravity_lock["pd_execution"]),
            ]
        )
        if bool(
            gravity_lock.get("external_contact_detection_enabled", False)
        ):
            command.extend(
                [
                    "--gravity-lock-external-torque-thresholds",
                    ",".join(
                        str(value)
                        for value in gravity_lock[
                            "external_contact_torque_threshold_nm"
                        ]
                    ),
                    "--gravity-lock-external-bias-limits",
                    ",".join(
                        str(value)
                        for value in gravity_lock[
                            "external_contact_bias_limit_nm"
                        ]
                    ),
                    "--gravity-lock-external-release-ratio",
                    str(gravity_lock["external_contact_release_ratio"]),
                    "--gravity-lock-external-on-s",
                    str(gravity_lock["external_contact_on_duration_s"]),
                    "--gravity-lock-external-off-s",
                    str(gravity_lock["external_contact_off_duration_s"]),
                    "--gravity-lock-external-residual-filter-tau-s",
                    str(
                        gravity_lock[
                            "external_contact_residual_filter_time_constant_s"
                        ]
                    ),
                    "--gravity-lock-external-acceleration-filter-tau-s",
                    str(
                        gravity_lock[
                            "external_contact_acceleration_filter_time_constant_s"
                        ]
                    ),
                    "--gravity-lock-external-bias-adaptation-tau-s",
                    str(
                        gravity_lock[
                            "external_contact_bias_adaptation_time_constant_s"
                        ]
                    ),
                ]
            )
    command.extend(payload_arguments(config["payload"]))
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


def print_plan(
    config: dict,
    motors: list[int],
    gravity_mode: str,
    csv_enabled: bool,
) -> None:
    runtime = config["deployment"]["runtime"]
    gravity = config["gravity"]
    scales = gravity.get("tau_scale", [])
    limits = gravity.get("torque_limit_nm", [])
    kp = gravity.get("kp", [])
    kd = gravity.get("kd", [])
    gravity_lock = config["gravity_lock"]
    payload = config["payload"]
    print("\n即将启动 C++ 重力补偿：")
    print(f"  重力轴：{', '.join(f'J{motor}' for motor in motors)}")
    print(
        f"  设备：{runtime['device']}，"
        f"控制频率：{float(runtime['control_rate_hz']):g} Hz"
    )
    print(f"  CSV记录：{'开启' if csv_enabled else '关闭（正常运行推荐）'}")
    startup_ramp_s = float(gravity.get("startup_ramp_s", 2.0))
    print(
        f"  无冲击启动：重力前馈在 {startup_ramp_s:g} s 内由0%平滑渐入100%"
    )
    print("  渐入完成前请继续托住机械臂")
    if gravity_mode == "free":
        print("  控制模式：普通重力补偿（纯 G(q)，运行时 Kp=0、Kd=0）")
        print("  特点：拖动更轻，但快速松手后没有速度阻尼")
        effective_kp = [0.0] * 6
        effective_kd = [0.0] * 6
    elif gravity_mode == "damped":
        print("  控制模式：带阻尼重力补偿（G(q)-Kd·dq，Kp保持配置值）")
        print("  特点：拖动稍重，但停止和松手时更稳定")
        effective_kp = kp
        effective_kd = kd
    else:
        print("  控制模式：末端速度锁止重力补偿")
        print("  静止：锁住当前位置，需要稍用力才能开始推动")
        print("  拖动：超过末端速度阈值后参考位置跟随，不拉回启动姿态")
        print("  松手：停稳后锁在新位置，小积分抵消轻微恒定负载")
        print(
            "  减速锁定：松手后先以独立Kd制动，停稳后再捕获位置，"
            "避免越过目标后回弹"
        )
        if bool(
            gravity_lock.get("external_contact_detection_enabled", False)
        ):
            thresholds = gravity_lock["external_contact_torque_threshold_nm"]
            print(
                "  外力判据：Pinocchio动力学残差；持续推力才保持FOLLOW，"
                "松手后进入BRAKING阻尼减速"
            )
            print(
                "  六轴外力阈值："
                + ", ".join(
                    f"J{index + 1}={float(value):g} N·m"
                    for index, value in enumerate(thresholds)
                )
            )
        print(
            "  防下落捕获：最长跟随 "
            f"{float(gravity_lock['max_follow_duration_s']):g} s，"
            "随后短时强制BRAKING以制停未知负载"
        )
        print(f"  PD执行位置：{gravity_lock['pd_execution']}")
        print(
            "  释放阈值："
            f"线速度={float(gravity_lock['linear_release_threshold_m_s']):g} m/s，"
            f"角速度={float(gravity_lock['angular_release_threshold_rad_s']):g} rad/s"
        )
        print(
            "  锁定积分 Ki："
            + ", ".join(
                f"J{index + 1}={float(value):g}"
                for index, value in enumerate(gravity_lock["ki"])
            )
        )
        print(
            "  静态偏置预加载："
            + ", ".join(
                f"J{index + 1}={float(value):g}"
                for index, value in enumerate(
                    gravity_lock["integral_bias_preload_scale"]
                )
            )
        )
        print(
            "  六轴锁定速度阈值："
            + ", ".join(
                f"J{index + 1}={float(value):g} rad/s"
                for index, value in enumerate(
                    gravity_lock["joint_relock_speed_limit_rad_s"]
                )
            )
        )
        effective_kp = gravity_lock["kp"]
        effective_kd = gravity_lock["kd"]
    print(
        f"  固定负载：{payload.get('payload', 'unnamed')}，"
        f"质量={float(payload['mass_kg']):g} kg，"
        f"挂载坐标系={payload['frame']}"
    )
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
        print(
            f"  J{motor}: 重力比例={scale:.1f}%，"
            f"Kp={float(effective_kp[motor - 1]):g}，"
            f"Kd={float(effective_kd[motor - 1]):g}，力矩上限={limit:g} N·m"
        )
    transport_type = str(runtime.get("transport", {}).get("type", ""))
    if "high_torque" in transport_type:
        print(
            "  J7夹爪：每周期零力矩MIT随行并监测反馈；"
            "不作为第七个Pinocchio重力自由度"
        )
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


def choose_gravity_mode() -> str | None:
    """Choose only the runtime control law; hardware ownership stays in witd."""
    while True:
        print("\n选择重力补偿模式")
        print("  1  普通重力补偿：G(q)，拖动更轻")
        print("  2  带阻尼重力补偿：G(q)-Kd·dq，停止更稳定")
        print("  3  末端速度锁止：推动后跟随，停稳后锁在新位置")
        print("  q  取消")
        choice = input("请选择 > ").strip().lower()
        if choice in {"q", "quit", "exit"}:
            return None
        if choice == "1":
            return "free"
        if choice == "2":
            return "damped"
        if choice == "3":
            return "velocity_lock"
        print("无效选择，请输入 1、2、3 或 q。")


def choose_motors(default_motors: list[int]) -> list[int] | None:
    while True:
        print("\nWIT 重力补偿启动器")
        print("  1  整机 J1～J6 重力补偿（HT的J7夹爪自动随行）")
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
    gravity_mode = choose_gravity_mode()
    if gravity_mode is None:
        print("已取消，未访问硬件。")
        return 0
    csv_enabled = choose_csv(bool(config.get("csv_default", False)))
    if csv_enabled is None:
        print("已取消，未访问硬件。")
        return 0
    print_plan(config, motors, gravity_mode, csv_enabled)
    confirmation = input("确认已托住机械臂，按回车启动（输入 q 取消）> ").strip().lower()
    if confirmation in {"q", "quit", "exit"}:
        print("已取消，未访问硬件。")
        return 0
    if confirmation:
        print("未识别输入，已取消；启动时请直接按回车。")
        return 0
    process = subprocess.Popen(
        build_command(config, motors, gravity_mode, csv_enabled),
        cwd=PROJECT_ROOT,
        env=witd_environment(),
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
