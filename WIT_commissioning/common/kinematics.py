"""Shared FK/IK simulation and real-arm control for the motion programs."""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
from urllib.parse import urlsplit

from WIT_commissioning.common.witd_launcher import (
    PROJECT_ROOT,
    active_controller,
    active_file,
    active_payload,
    commissioning_profile,
    payload_arguments,
    verify_witd,
    witd_environment,
)


def _environment_float(name: str, fallback: float) -> float:
    value = os.environ.get(name)
    return fallback if value is None else float(value)


def _environment_six_axis(name: str, fallback: list[float]) -> list[float]:
    value = os.environ.get(name)
    if value is None:
        return fallback
    result = [float(item.strip()) for item in value.split(",")]
    if len(result) != 6 or any(item <= 0.0 for item in result):
        raise ValueError(f"{name} 必须是六个逗号分隔的正数")
    return result


def _endpoint_is_listening(value: str, default_port: int) -> bool:
    parsed = urlsplit(value if "://" in value else f"tcp://{value}")
    host = parsed.hostname or "127.0.0.1"
    port = parsed.port or default_port
    try:
        with socket.create_connection((host, port), timeout=0.2):
            return True
    except OSError:
        return False


def load_console_config(payload_override: Path | None = None) -> dict:
    data = commissioning_profile()
    config = data.get("console", {}).get("kinematics_console", {})
    if not isinstance(config, dict):
        raise RuntimeError("Wit_Rebot_commissioning.yaml 中 kinematics_console 必须是映射")
    _, deployment = active_file("deployment")
    config = dict(config)
    config["deployment"] = deployment
    runtime = deployment.get("runtime", {})
    if not isinstance(runtime, dict):
        raise RuntimeError("deployment.runtime 必须是映射")
    _, mit = active_controller("mit")
    config["mit"] = mit
    _, posvel = active_controller("posvel")
    config["posvel"] = posvel
    payload_path, payload = active_payload(payload_override)
    config["payload"] = payload
    config["payload_path"] = payload_path
    # 使DM/HT共用同一启动脚本，但不允许交叉使用编译期profile。
    config["witd"] = runtime.get("executable", data.get("witd"))
    config["runtime_url"] = data.get("runtime_url", "http://127.0.0.1:8765")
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


def run_real(
    mode: str,
    config: dict,
    *,
    two_point_target_rad: tuple[float, ...] | None = None,
) -> int:
    runtime_url = str(config.get("runtime_url", "http://127.0.0.1:8765"))
    if _endpoint_is_listening(runtime_url, 8765):
        print(
            "启动失败：已有 witd 正在占用机械臂，不能再启动第二个实机控制进程。\n"
            "若 Motion Studio 已连接实机，请直接使用网页控制；需要安全回零时运行：\n"
            "  python WIT_commissioning/demos/05_Wit_rebot_safe_home.py\n"
            "若要使用本运动学终端，请先在网页中执行受控回零，等待状态变为未连接后再运行。",
            file=sys.stderr,
        )
        return 2
    witd = verify_witd(config.get("witd"))
    defaults = config.get("real_arm_defaults", {})
    runtime = config.get("deployment", {}).get("runtime", {})
    device = str(runtime.get("device", "/dev/ttyACM0"))
    default_rate_hz = float(
        defaults.get("rate_hz", runtime.get("control_rate_hz", 200.0))
    )
    # MIT使用单独的已验证频率，不跟随POS_VEL的通用频率。
    rate_hz = (
        float(defaults.get("mit_rate_hz", default_rate_hz))
        if mode == "mit"
        else default_rate_hz
    )
    move_duration_s = _environment_float(
        "WIT_KINEMATICS_MOVE_DURATION_S",
        float(defaults.get("move_duration_s", 4.0)),
    )
    movel_linear_speed = _environment_float(
        "WIT_KINEMATICS_MOVEL_LINEAR_SPEED_M_S",
        float(defaults.get("movel_linear_speed_m_s", 0.05)),
    )
    movel_angular_speed = _environment_float(
        "WIT_KINEMATICS_MOVEL_ANGULAR_SPEED_RAD_S",
        float(defaults.get("movel_angular_speed_rad_s", 0.5)),
    )
    settle_s = _environment_float(
        "WIT_KINEMATICS_SETTLE_S",
        float(defaults.get("settle_s", 1.0)),
    )
    if settle_s < 0.0:
        raise ValueError("WIT_KINEMATICS_SETTLE_S 不能小于0")
    # Normal commissioning keeps the configured precision wait.  Automated
    # motion-only replays may shorten it without changing the robot profile.
    settle_timeout_s = _environment_float(
        "WIT_KINEMATICS_SETTLE_TIMEOUT_S",
        float(defaults.get("settle_timeout_s", 8.0)),
    )
    if settle_timeout_s <= 0.0:
        raise ValueError("WIT_KINEMATICS_SETTLE_TIMEOUT_S 必须大于0")
    safe_home_on_exit = bool(defaults.get("safe_home_on_exit", True))
    safe_home_velocity_limit = float(
        defaults.get("safe_home_velocity_limit_rad_s", 0.5)
    )
    joint_velocity_limits = defaults.get(
        "joint_velocity_limits_rad_s",
        [0.5, 0.5, 0.5, 1.0, 1.0, 1.0],
    )
    if not isinstance(joint_velocity_limits, list) or len(joint_velocity_limits) != 6:
        raise ValueError("joint_velocity_limits_rad_s 必须包含六个数")
    joint_velocity_limits = [float(value) for value in joint_velocity_limits]
    joint_velocity_limits = _environment_six_axis(
        "WIT_KINEMATICS_JOINT_VELOCITY_LIMITS", joint_velocity_limits
    )
    posvel_config = config.get("posvel", {})
    if not isinstance(posvel_config, dict):
        raise ValueError("POS_VEL控制器配置必须是映射")
    posvel_trajectory = dict(defaults.get("posvel_trajectory", {}))
    controller_trajectory = posvel_config.get("trajectory", {})
    if not isinstance(controller_trajectory, dict):
        raise ValueError("POS_VEL控制器trajectory必须是映射")
    # 通用commissioning配置提供默认值，具体机器人可在自己的POS_VEL
    # 控制器配置中覆盖。这样DM与HT仍共用启动器，但不会共用动态参数。
    posvel_trajectory.update(controller_trajectory)
    if not isinstance(posvel_trajectory, dict):
        raise ValueError("posvel_trajectory 必须是映射")
    posvel_trajectory_type = str(
        posvel_trajectory.get("type", "minimum_jerk")
    ).strip().lower()
    if posvel_trajectory_type not in {"minimum_jerk", "ruckig"}:
        raise ValueError("posvel_trajectory.type 必须是 minimum_jerk 或 ruckig")
    posvel_minimum_duration = float(
        posvel_trajectory.get("minimum_duration_s", 0.5)
    )

    def trajectory_six_axis(key: str, fallback: list[float]) -> list[float]:
        values = posvel_trajectory.get(key, fallback)
        if not isinstance(values, list) or len(values) != 6:
            raise ValueError(f"posvel_trajectory.{key} 必须包含六个数")
        result = [float(value) for value in values]
        if any(value <= 0.0 for value in result):
            raise ValueError(f"posvel_trajectory.{key} 必须全部大于零")
        return result

    posvel_max_acceleration = trajectory_six_axis(
        "max_acceleration_rad_s2", [0.5, 0.5, 0.5, 1.0, 1.0, 1.0]
    )
    posvel_max_acceleration = _environment_six_axis(
        "WIT_KINEMATICS_POSVEL_MAX_ACCELERATIONS", posvel_max_acceleration
    )
    posvel_max_velocity = trajectory_six_axis(
        "max_velocity_rad_s", joint_velocity_limits
    )
    posvel_max_velocity = _environment_six_axis(
        "WIT_KINEMATICS_POSVEL_MAX_VELOCITIES", posvel_max_velocity
    )
    if any(
        trajectory_limit > motor_limit
        for trajectory_limit, motor_limit in zip(
            posvel_max_velocity, joint_velocity_limits
        )
    ):
        raise ValueError(
            "posvel轨迹速度上限不能大于对应的电机速度上限"
        )
    posvel_max_jerk = trajectory_six_axis(
        "max_jerk_rad_s3", [2.0, 2.0, 2.0, 4.0, 4.0, 4.0]
    )
    posvel_max_jerk = _environment_six_axis(
        "WIT_KINEMATICS_POSVEL_MAX_JERKS", posvel_max_jerk
    )
    cartesian_trim = posvel_config.get(
        "continuous_tracking_compensation",
        posvel_config.get(
            "cartesian_endpoint_trim",
            defaults.get("cartesian_endpoint_trim", {}),
        ),
    )
    if not isinstance(cartesian_trim, dict):
        raise ValueError("continuous_tracking_compensation 必须是映射")
    cartesian_trim_enabled = bool(cartesian_trim.get("enabled", False))
    cartesian_trim_rate_hz = float(cartesian_trim.get("rate_hz", 10.0))
    cartesian_trim_gain = float(cartesian_trim.get("gain", 0.25))
    cartesian_trim_step = float(
        cartesian_trim.get("maximum_step_rad", 0.002)
    )
    cartesian_trim_limit = float(
        cartesian_trim.get("maximum_total_rad", 0.02)
    )
    cartesian_trim_deadband_config = cartesian_trim.get(
        "correction_deadband_rad", 0.0001
    )
    cartesian_trim_deadbands = None
    if isinstance(cartesian_trim_deadband_config, list):
        if len(cartesian_trim_deadband_config) != 6:
            raise ValueError(
                "continuous_tracking_compensation.correction_deadband_rad "
                "必须包含J1～J6六个数值"
            )
        cartesian_trim_deadbands = [
            float(value) for value in cartesian_trim_deadband_config
        ]
        cartesian_trim_deadband = cartesian_trim_deadbands[0]
    else:
        cartesian_trim_deadband = float(cartesian_trim_deadband_config)
    cartesian_trim_delay = float(cartesian_trim.get("delay_s", 0.5))
    cartesian_trim_velocity_gate = float(
        cartesian_trim.get("velocity_gate_rad_s", 0.05)
    )
    cartesian_trim_settle_velocity_limit = float(
        cartesian_trim.get("settle_velocity_limit_rad_s", 0.10)
    )
    if not 0.01 <= cartesian_trim_settle_velocity_limit <= 1.0:
        raise ValueError(
            "continuous_tracking_compensation.settle_velocity_limit_rad_s "
            "必须在 [0.01, 1.0]"
        )
    cartesian_trim_start_fraction = float(
        cartesian_trim.get("start_fraction", 0.5)
    )
    cartesian_trim_motors = cartesian_trim.get(
        "motor_ids", [1, 2, 3, 4, 5, 6]
    )
    if (
        not isinstance(cartesian_trim_motors, list)
        or not cartesian_trim_motors
        or any(
            not isinstance(value, int) or value < 1 or value > 6
            for value in cartesian_trim_motors
        )
    ):
        raise ValueError(
            "continuous_tracking_compensation.motor_ids "
            "必须是J1～J6的非空列表"
        )
    mit_config = config.get("mit", {})
    if not isinstance(mit_config, dict):
        raise ValueError("MIT控制器配置必须是映射")

    def six_axis(key: str) -> list[float]:
        values = mit_config.get(key)
        if not isinstance(values, list) or len(values) != 6:
            raise ValueError(f"{key} 必须包含六个数")
        return [float(value) for value in values]

    mit_kp = six_axis("kp")
    mit_kd = six_axis("kd")
    mit_tau_scale = six_axis("tau_scale")
    mit_negative_bias = six_axis("negative_direction_bias_nm")
    mit_positive_bias = six_axis("positive_direction_bias_nm")

    verbose = os.environ.get("WIT_CONSOLE_VERBOSE") == "1"
    if verbose:
        print("\n即将进入 WIT 实机交互控制：")
        print(f"  模式：{mode.upper()}，设备：{device}，控制频率：{rate_hz:g} Hz")
        if mode == "posvel" and posvel_trajectory_type == "ruckig":
            print(
                "  轨迹规划：Ruckig jerk限幅S曲线，"
                f"最短时间={posvel_minimum_duration:g} s"
            )
            print(
                "  六轴轨迹速度上限："
                + ", ".join(
                    f"J{i + 1}={value:g}"
                    for i, value in enumerate(posvel_max_velocity)
                )
                + " rad/s"
            )
            print(
                "  六轴加速度上限："
                + ", ".join(
                    f"J{i + 1}={value:g}"
                    for i, value in enumerate(posvel_max_acceleration)
                )
                + " rad/s²"
            )
            print(
                "  六轴jerk上限："
                + ", ".join(
                    f"J{i + 1}={value:g}"
                    for i, value in enumerate(posvel_max_jerk)
                )
                + " rad/s³"
            )
        else:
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
        print(
            "  MoveL TCP限制："
            f"平移<={movel_linear_speed:g} m/s，"
            f"旋转<={movel_angular_speed:g} rad/s"
        )
        if mode == "posvel":
            if cartesian_trim_enabled:
                print(
                    "  POS_VEL连续反馈补偿："
                    f"{cartesian_trim_rate_hz:g} Hz，增益={cartesian_trim_gain:g}，"
                    f"单次<={cartesian_trim_step:g} rad，"
                    f"累计<={cartesian_trim_limit:g} rad，"
                    f"死区={cartesian_trim_deadband:g} rad，"
                    f"延迟={cartesian_trim_delay:g} s，"
                    "关节=" + ",".join(f"J{value}" for value in cartesian_trim_motors)
                )
                if cartesian_trim_deadbands is not None:
                    print(
                        "  POS_VEL六轴补偿死区："
                        + ", ".join(
                            f"J{i + 1}={value:g}"
                            for i, value in enumerate(cartesian_trim_deadbands)
                        )
                        + " rad"
                    )
            else:
                print("  POS_VEL连续反馈补偿：关闭")
        if mode == "mit":
            print(
                "  MIT Kp：" + ", ".join(
                    f"J{i + 1}={value:g}" for i, value in enumerate(mit_kp)
                )
            )
            print(
                "  MIT Kd：" + ", ".join(
                    f"J{i + 1}={value:g}" for i, value in enumerate(mit_kd)
                )
            )
            print(
                "  MIT重力前馈比例：" + ", ".join(
                    f"J{i + 1}={value:g}" for i, value in enumerate(mit_tau_scale)
                )
            )
            print(
                "  MIT方向补偿(负向/正向)：" + ", ".join(
                    f"J{i + 1}={negative:g}/{positive:g} N·m"
                    for i, (negative, positive) in enumerate(
                        zip(mit_negative_bias, mit_positive_bias)
                    )
                )
            )
            payload = config["payload"]
            print(
                f"  MIT固定负载：{payload.get('payload', 'unnamed')}，"
                f"质量={float(payload['mass_kg']):g} kg，"
                f"挂载坐标系={payload['frame']}"
            )
        print("  关节目标可覆盖URDF范围；程序会按速度上限自动延长运动时间。")
        print("  q/z/第一次Ctrl+C会先慢速回零再失能；stop或第二次Ctrl+C立即失能。")
        print("  当前没有碰撞检测，启动前必须托住机械臂并清空工作区。")
    else:
        print(f"\n实机运动学 {mode.upper()} · {rate_hz:g} Hz")
        exit_action = "回零后失能" if safe_home_on_exit else "直接失能"
        print(f"  q / z / 首次 Ctrl+C：{exit_action}；stop / 再次 Ctrl+C：立即失能")
        print("  启动前托住机械臂、清空工作区并准备断电。当前无碰撞检测。")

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
        "--movel-linear-speed",
        f"{movel_linear_speed:g}",
        "--movel-angular-speed",
        f"{movel_angular_speed:g}",
        "--settle-s",
        f"{settle_s:g}",
        "--console-settle-timeout-s",
        f"{settle_timeout_s:g}",
        "--safe-home-velocity-limit",
        f"{safe_home_velocity_limit:g}",
        "--joint-velocity-limits",
        ",".join(f"{value:g}" for value in joint_velocity_limits),
        "--confirm-kinematics-console",
    ]
    simulator = os.environ.get("WIT_SIMULATOR_ENDPOINT", "").strip()
    if simulator:
        # Simulator demos still use the exact same witd console and controller
        # code.  The environment variable only replaces the physical motor
        # transport with a localhost WIT_SIMULATOR/1 endpoint.
        if "@" not in simulator:
            raise ValueError(
                "WIT_SIMULATOR_ENDPOINT 必须为 backend@127.0.0.1:port"
            )
        backend, endpoint = simulator.split("@", 1)
        host, separator, port = endpoint.rpartition(":")
        if (
            not backend
            or separator != ":"
            or host not in {"127.0.0.1", "localhost"}
            or not port.isdigit()
            or not 1 <= int(port) <= 65535
        ):
            raise ValueError(
                "仿真器仅允许 backend@127.0.0.1:port 本机端点"
            )
        command.extend(["--simulator", simulator])
    command.extend(payload_arguments(config["payload"]))
    if two_point_target_rad is not None:
        command.extend([
            "--console-two-point-target",
            ",".join(f"{value:g}" for value in two_point_target_rad),
        ])
    if mode == "mit":
        command.extend([
            "--mit-kp-list",
            ",".join(f"{value:g}" for value in mit_kp),
            "--mit-kd-list",
            ",".join(f"{value:g}" for value in mit_kd),
            "--mit-tau-scales",
            ",".join(f"{value:g}" for value in mit_tau_scale),
            "--mit-negative-direction-biases",
            ",".join(f"{value:g}" for value in mit_negative_bias),
            "--mit-positive-direction-biases",
            ",".join(f"{value:g}" for value in mit_positive_bias),
            "--mit-direction-velocity-deadband",
            f"{float(mit_config['direction_velocity_deadband_rad_s']):g}",
            "--mit-direction-bias-ramp",
            f"{float(mit_config['bias_ramp_nm_per_s']):g}",
        ])
    else:
        if posvel_trajectory_type == "ruckig":
            command.extend([
                "--posvel-jerk-limited-trajectory",
                "--posvel-minimum-duration-s",
                f"{posvel_minimum_duration:g}",
                "--posvel-trajectory-velocity-limits",
                ",".join(f"{value:g}" for value in posvel_max_velocity),
                "--posvel-max-accelerations",
                ",".join(f"{value:g}" for value in posvel_max_acceleration),
                "--posvel-max-jerks",
                ",".join(f"{value:g}" for value in posvel_max_jerk),
            ])
    if mode == "posvel" and cartesian_trim_enabled:
        command.extend([
            "--posvel-cartesian-trim",
            "--posvel-cartesian-trim-rate-hz",
            f"{cartesian_trim_rate_hz:g}",
            "--posvel-cartesian-trim-gain",
            f"{cartesian_trim_gain:g}",
            "--posvel-cartesian-trim-step",
            f"{cartesian_trim_step:g}",
            "--posvel-cartesian-trim-limit",
            f"{cartesian_trim_limit:g}",
            "--posvel-cartesian-trim-deadband",
            f"{cartesian_trim_deadband:g}",
            "--posvel-cartesian-trim-delay-s",
            f"{cartesian_trim_delay:g}",
            "--posvel-cartesian-trim-velocity-gate",
            f"{cartesian_trim_velocity_gate:g}",
            "--posvel-cartesian-trim-settle-velocity-limit",
            f"{cartesian_trim_settle_velocity_limit:g}",
            "--posvel-cartesian-trim-start-fraction",
            f"{cartesian_trim_start_fraction:g}",
            "--posvel-cartesian-trim-motors",
            ",".join(str(value) for value in cartesian_trim_motors),
        ])
        if cartesian_trim_deadbands is not None:
            command.extend([
                "--posvel-cartesian-trim-deadbands",
                ",".join(f"{value:g}" for value in cartesian_trim_deadbands),
            ])
    if safe_home_on_exit:
        command.append("--safe-home-on-exit")
    if verbose:
        command.append("--console-verbose")
    if bool(defaults.get("read_only_rpc", False)):
        endpoint = urlsplit(str(config["runtime_url"]))
        if endpoint.hostname not in {"127.0.0.1", "localhost"}:
            raise RuntimeError("运动学只读RPC必须使用localhost")
        command.extend(
            [
                "--read-only-rpc",
                "--rpc-host", endpoint.hostname,
                "--rpc-port", str(endpoint.port or 8765),
            ]
        )
    try:
        confirmation = input(
            "确认已托住机械臂、清空工作区并准备断电，按回车启动"
            "（输入 q 取消）> "
        ).strip().lower()
    except (KeyboardInterrupt, EOFError):
        print("\n已取消，未访问硬件。")
        return 0
    if confirmation:
        print("已取消实机控制；仅空回车确认启动。")
        return 0
    # Keep Python alive while witd owns the motors. Ctrl+C is delivered to the
    # whole foreground process group, so Python must not raise
    # KeyboardInterrupt before witd finishes its controlled-exit transition.
    process = subprocess.Popen(
        command,
        cwd=PROJECT_ROOT,
        env=witd_environment(witd),
    )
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
    print("  3  POS_VEL 实机：MoveJ、MoveL、Jog、FK/IK")
    print("  4  MIT 实机：MoveJ、MoveL、Jog、FK/IK")
    print("  仿真内按 z：关闭当前仿真并返回本菜单")
    print("  实机内输入 home：慢速回零并保持；z：回零、失能并返回本菜单")
    print("  实机内第一次 Ctrl+C：回零并失能；stop/第二次 Ctrl+C：立即失能")
    print("  q  退出")


def parse_arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "启动现有 Pinocchio/C++ 运动学任务；ROS2 入口只负责选择任务"
        )
    )
    parser.add_argument(
        "--mode",
        choices=("menu", "fk", "ik", "posvel", "mit"),
        default="menu",
        help="跳过主菜单；默认 menu 保持原交互方式",
    )
    parser.add_argument("--payload", type=Path, help="仅本次实机控制使用的负载配置")
    return parser.parse_args()


def main() -> int:
    arguments = parse_arguments()
    config = load_console_config(arguments.payload)
    if arguments.mode == "fk":
        return run_python("WIT_visualization/wit_visualization/meshcat/fk_viewer.py")
    if arguments.mode == "ik":
        print("提示：RPY 单位为弧度；只输入 XYZ 时仅约束位置。")
        return run_python("WIT_visualization/wit_visualization/meshcat/ik_viewer.py")
    if arguments.mode in {"posvel", "mit"}:
        return run_real(arguments.mode, config)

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
