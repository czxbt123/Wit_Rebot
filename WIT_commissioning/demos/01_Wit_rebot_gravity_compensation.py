#!/usr/bin/env python3
"""Interactive launcher for the C++ full-arm gravity controller.

Python owns only the menu and configuration. The real-time loop, hardware,
safety supervision and motor lifecycle remain exclusively in C++ witd.
"""

from __future__ import annotations

import argparse
import json
import os
import signal
import socket
import subprocess
import sys
import threading
from pathlib import Path
from urllib.error import HTTPError, URLError
from urllib.parse import quote, urlsplit
from urllib.request import Request, urlopen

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
    verify_witd,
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
        raise RuntimeError("Wit_Rebot_commissioning.yaml 中 gravity_console 必须是映射")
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


def _loopback_endpoint(value: str, default_port: int) -> tuple[str, int]:
    parsed = urlsplit(value if "://" in value else f"http://{value}")
    if parsed.scheme != "http" or parsed.hostname not in {"127.0.0.1", "localhost"}:
        raise RuntimeError("控制端点只允许本机 HTTP loopback")
    return parsed.hostname, parsed.port or default_port


def _endpoint_is_listening(value: str, default_port: int) -> bool:
    host, port = _loopback_endpoint(value, default_port)
    try:
        with socket.create_connection((host, port), timeout=0.3):
            return True
    except OSError:
        return False


def _web_request(
    endpoint: str,
    method: str,
    path: str,
    payload: dict | None = None,
) -> dict:
    host, port = _loopback_endpoint(endpoint, 8088)
    body = None if payload is None else json.dumps(payload).encode("utf-8")
    request = Request(
        f"http://{host}:{port}{path}",
        data=body,
        method=method,
        headers={"Content-Type": "application/json"},
    )
    try:
        with urlopen(request, timeout=4.0) as response:
            result = json.load(response)
    except HTTPError as exc:
        try:
            detail = json.loads(exc.read().decode("utf-8")).get("detail")
        except Exception:  # noqa: BLE001
            detail = None
        raise RuntimeError(detail or f"Web API 返回 HTTP {exc.code}") from exc
    except (URLError, TimeoutError) as exc:
        raise RuntimeError(f"无法连接 Motion Studio：{exc}") from exc
    if not isinstance(result, dict):
        raise RuntimeError("Motion Studio 返回了无效响应")
    return result


def run_via_motion_studio(
    session_id: str,
    endpoint: str,
    motors: list[int],
    gravity_mode: str,
    csv_enabled: bool,
) -> int:
    """Run one task through the browser-owned ROS session and existing witd."""
    status_path = f"/api/demos/status?session_id={quote(session_id, safe='')}"
    initial = _web_request(endpoint, "GET", status_path)
    if not initial.get("ros_connected") or not initial.get("feedback_valid"):
        raise RuntimeError("网页 ROS 会话或关节反馈未就绪")
    started = _web_request(endpoint, "POST", "/api/demos/gravity", {
        "session_id": session_id,
        "mode": gravity_mode,
        "motor_ids": motors,
        "csv_enabled": csv_enabled,
        "safety_confirmed": True,
    })
    task = started.get("task", {})
    if task.get("kind") != "gravity" or not task.get("active"):
        raise RuntimeError(task.get("error") or "witd 未确认进入重力补偿")

    print("已通过当前网页 ROS 会话进入重力补偿。")
    print("按 Ctrl+C 停止；停止后保持 ROS 连接和失能状态。", flush=True)
    stop_requested = threading.Event()
    previous_handlers: dict[int, object] = {}

    def request_stop(_signum: int, _frame: object) -> None:
        if not stop_requested.is_set():
            print("\n已请求停止重力补偿……", flush=True)
        stop_requested.set()

    for signal_name in ("SIGINT", "SIGTERM", "SIGHUP"):
        signum = getattr(signal, signal_name, None)
        if signum is not None:
            previous_handlers[signum] = signal.getsignal(signum)
            signal.signal(signum, request_stop)
    try:
        while not stop_requested.wait(0.5):
            current = _web_request(endpoint, "GET", status_path)
            current_task = current.get("task", {})
            if not current_task.get("active"):
                if current_task.get("error"):
                    raise RuntimeError(current_task["error"])
                print("重力补偿已由 witd 停止。")
                return 0
    finally:
        try:
            stopped = _web_request(endpoint, "POST", "/api/demos/stop", {
                "session_id": session_id,
            })
            stopped_task = stopped.get("task", {})
            if stopped_task.get("active"):
                raise RuntimeError("停止请求返回后任务仍处于活动状态")
            print("已停止并保持失能；ROS 连接与关节反馈保留。", flush=True)
        finally:
            for signum, handler in previous_handlers.items():
                signal.signal(signum, handler)
    return 0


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
        str(config.get("verified_witd") or find_witd(config.get("witd"))),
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
    simulator = os.environ.get("WIT_SIMULATOR_ENDPOINT", "").strip()
    if simulator:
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
    labels = {
        "free": "普通重力补偿",
        "damped": "带阻尼重力补偿",
        "velocity_lock": "末端速度锁止",
    }
    axes = ", ".join(f"J{motor}" for motor in motors)
    ramp_s = float(config["gravity"].get("startup_ramp_s", 2.0))
    payload = config["payload"]
    print(f"\n{labels[gravity_mode]} · {axes} · {float(runtime['control_rate_hz']):g} Hz")
    print(f"  CSV：{'开启' if csv_enabled else '关闭'}；负载：{payload.get('payload', 'unnamed')}")
    print(f"  重力前馈将在 {ramp_s:g} s 内渐入，稳定前请继续托住机械臂。")
    if config.get("exit_policy", "home") == "home":
        print("  q / 首次 Ctrl+C：回零后失能；再次 Ctrl+C：立即失能。")
    else:
        print("  q / Ctrl+C：直接失能。")
    print("  启动前托住机械臂、清空工作区并准备断电。")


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


def parse_arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="启动现有 C++ 重力补偿任务；不在 Python/ROS2 中实现控制环"
    )
    parser.add_argument(
        "--mode",
        choices=("menu", "free", "damped", "velocity_lock"),
        default="menu",
        help="跳过模式菜单；默认 menu 保持原交互方式",
    )
    parser.add_argument(
        "--motors",
        help="跳过关节菜单，例如 1,2,3,4,5,6",
    )
    csv_group = parser.add_mutually_exclusive_group()
    csv_group.add_argument(
        "--csv", dest="csv_enabled", action="store_true",
        help="跳过 CSV 菜单并开启记录",
    )
    csv_group.add_argument(
        "--no-csv", dest="csv_enabled", action="store_false",
        help="跳过 CSV 菜单并关闭记录",
    )
    parser.set_defaults(csv_enabled=None)
    return parser.parse_args()


def main() -> int:
    arguments = parse_arguments()
    config = load_config()
    default_motors = parse_motors(
        ",".join(
            str(value)
            for value in config.get("default_motors", [1, 2, 3, 4, 5, 6])
        )
    )
    try:
        motors = (
            parse_motors(arguments.motors)
            if arguments.motors is not None
            else choose_motors(default_motors)
        )
        if motors is None:
            return 0
        gravity_mode = (
            choose_gravity_mode() if arguments.mode == "menu" else arguments.mode
        )
        if gravity_mode is None:
            print("已取消，未访问硬件。")
            return 0
        csv_enabled = (
            choose_csv(bool(config.get("csv_default", False)))
            if arguments.csv_enabled is None
            else arguments.csv_enabled
        )
        if csv_enabled is None:
            print("已取消，未访问硬件。")
            return 0
        print_plan(config, motors, gravity_mode, csv_enabled)
        confirmation = input("确认已托住机械臂，按回车启动（输入 q 取消）> ").strip().lower()
    except (KeyboardInterrupt, EOFError):
        print("\n已取消，未访问硬件。")
        return 0
    if confirmation in {"q", "quit", "exit"}:
        print("已取消，未访问硬件。")
        return 0
    if confirmation:
        print("未识别输入，已取消；启动时请直接按回车。")
        return 0
    web_session = os.environ.get("WTZN_ROS_SESSION_ID", "").strip()
    if web_session:
        web_endpoint = os.environ.get(
            "WTZN_WEB_ENDPOINT", "http://127.0.0.1:8088"
        ).strip()
        try:
            return run_via_motion_studio(
                web_session, web_endpoint, motors, gravity_mode, csv_enabled
            )
        except RuntimeError as exc:
            print(f"启动失败：{exc}", file=sys.stderr)
            return 2

    runtime_url = str(config.get("runtime_url", "http://127.0.0.1:8765"))
    if _endpoint_is_listening(runtime_url, 8765):
        print(
            "启动失败：检测到 127.0.0.1:8765 已有常驻 witd。"
            "请连接 ROS 后从 Motion Studio 网页终端运行本脚本；"
            "为避免争用串口，本次不会另起 witd。",
            file=sys.stderr,
        )
        return 2

    config["verified_witd"] = verify_witd(config.get("witd"))
    command = build_command(config, motors, gravity_mode, csv_enabled)
    if os.environ.get("WIT_CONSOLE_VERBOSE") == "1":
        command.append("--console-verbose")
    process = subprocess.Popen(
        command,
        cwd=PROJECT_ROOT,
        env=witd_environment(Path(config["verified_witd"])),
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
