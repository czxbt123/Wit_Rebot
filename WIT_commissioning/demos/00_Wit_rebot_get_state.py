#!/usr/bin/env python3
"""Display local witd feedback and optional HighTorque temperature telemetry."""

from __future__ import annotations

import argparse
from contextlib import ExitStack
import json
import math
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time


PROJECT_ROOT = Path(__file__).resolve().parents[2]


def endpoint_address(endpoint: str) -> tuple[str, int]:
    host, separator, port = endpoint.rpartition(":")
    if separator and host in {"127.0.0.1", "localhost"} and port.isdecimal():
        if 1 <= int(port) <= 65535:
            return "127.0.0.1", int(port)
    raise argparse.ArgumentTypeError("请指定本机地址，例如 127.0.0.1:8765")


def request(sock: socket.socket, reader, command: bytes) -> dict:
    sock.sendall(command + b"\n")
    line = reader.readline()
    if not line:
        raise ConnectionError("witd 已断开")
    response = json.loads(line)
    if not isinstance(response, dict):
        raise ValueError("witd 返回了无效响应")
    if not response.get("ok"):
        raise ValueError(f"witd 拒绝读取状态：{response.get('error', '未知错误')}")
    return response


def format_number(value: object, decimals: int = 3) -> str:
    if not isinstance(value, (float, int)) or not math.isfinite(value):
        return "—"
    return f"{value:.{decimals}f}"


def format_snapshot(
    snapshot: dict, endpoint: str, temperatures: dict[int, float] | None = None,
    temperature_note: str | None = None,
) -> str:
    header = "轴        使能    状态码      位置 rad   速度 rad/s     力矩 N·m   反馈龄 ms"
    if temperatures is not None:
        header += "  上报温度 °C"
    lines = [
        f"电机监测 · {snapshot.get('backend', 'witd')} · {endpoint}",
        f"运行状态 {snapshot.get('state', '未知')}   |   Ctrl+C 关闭监测",
        "",
        header,
    ]
    for motor in snapshot.get("motors", []):
        motor_id = motor["motor_id"]
        label = "J7 夹爪" if motor_id == 7 else f"J{motor_id}     "
        status = motor.get("status_code")
        enabled = {0: "否", 1: "是"}.get(status, "—")
        age = motor.get("feedback_age_ms")
        note = ""
        if not motor.get("online"):
            note = "  无反馈"
        elif isinstance(age, (float, int)) and age > 250:
            note = "  反馈陈旧"
        row = (
            f"{label}   {enabled}   {status if status is not None else '—':>6}"
            f"  {format_number(motor.get('position')):>12}"
            f" {format_number(motor.get('velocity')):>12}"
            f" {format_number(motor.get('torque')):>12}"
            f" {format_number(age, 1):>11}"
        )
        if temperatures is not None:
            row += f" {format_number(temperatures.get(motor_id), 1):>11}"
        lines.append(row + note)
    if temperature_note:
        lines.append(temperature_note)
    if snapshot.get("fault"):
        lines.append(f"故障：{snapshot['fault']}")
    return "\n".join(lines)


def idle_observer_command(argv: list[str], port: int) -> tuple[list[str], dict]:
    # Existing remote/simulated RPC sources need only the standard library.
    if str(PROJECT_ROOT) not in sys.path:
        sys.path.insert(0, str(PROJECT_ROOT))
    try:
        from WIT_commissioning.common.witd_launcher import (
            active_file, find_witd, witd_environment,
        )
    except ModuleNotFoundError as error:
        if error.name != "yaml":
            raise
        from WIT_commissioning.common.python_environment import (
            reexec_with_project_python,
        )
        try:
            reexec_with_project_python(
                PROJECT_ROOT, Path(__file__), argv, "yaml"
            )
        except RuntimeError as environment_error:
            raise RuntimeError(str(environment_error)) from error

    runtime = active_file("deployment")[1]["runtime"]
    if runtime["transport"]["type"] != "high_torque_sdk_serial":
        raise RuntimeError("当前适配器没有配置独立失能监测，可连接运行中的 witd")
    executable = find_witd(runtime["executable"])
    return [str(executable), "--monitor-disabled", "--rpc-port", str(port)], witd_environment(executable)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="实时查看本机 witd 的只读电机反馈")
    parser.add_argument(
        "--endpoint", type=endpoint_address,
        help="仅连接指定的 witd 地址。省略时连接 127.0.0.1:8765，可自动启动 HT 失能采集",
    )
    parser.add_argument("--hz", type=float, default=5.0, help="刷新频率（默认 5 Hz）")
    parser.add_argument("--once", action="store_true", help="打印一次快照后退出")
    parser.add_argument(
        "--temperature-can", metavar="IFACE",
        help="通过独立 SocketCAN FD 接口低频读取高擎温度，例如 can0",
    )
    argv = sys.argv[1:] if argv is None else argv
    args = parser.parse_args(argv)
    if not 0.2 <= args.hz <= 20:
        parser.error("--hz 必须在 0.2 到 20 之间")
    if args.temperature_can:
        if str(PROJECT_ROOT) not in sys.path:
            sys.path.insert(0, str(PROJECT_ROOT))
        from WIT_commissioning.common.high_torque_temperature import HighTorqueTemperatureMonitor

        try:
            socket.if_nametoindex(args.temperature_can)
        except OSError:
            parser.error(f"未找到测温接口 {args.temperature_can}，请检查独立 CAN-FD 适配器")

    address = args.endpoint or ("127.0.0.1", 8765)
    endpoint = f"{address[0]}:{address[1]}"
    redraw = sys.stdout.isatty() and not args.once
    last_connection_message = None
    observer = None
    observer_log = None
    observer_detail = "等待控制会话或失能采集启动"
    retry_observer_at = 0.0
    deadline = time.monotonic() + 10
    if redraw:
        print("\033[?1049h", end="", flush=True)
    try:
        while True:
            try:
                with socket.create_connection(address, timeout=1) as sock:
                    with sock.makefile("rb") as reader, ExitStack() as temperature_resource:
                        hello = request(sock, reader, b"HELLO")
                        if hello.get("protocol") != "WIT_RPC/1":
                            raise ValueError("服务不支持 WIT_RPC/1")
                        last_connection_message = None
                        temperature_monitor = None
                        temperature_note = None
                        while True:
                            snapshot = request(sock, reader, b"TELEMETRY")
                            temperatures = None
                            if args.temperature_can:
                                temperatures = {}
                                if temperature_monitor is None and temperature_note is None:
                                    if hello.get("backend") != "high_torque":
                                        temperature_note = "上报温度仅适用于高擎后端"
                                    else:
                                        motor_ids = tuple(motor["motor_id"] for motor in snapshot["motors"])
                                        try:
                                            temperature_monitor = temperature_resource.enter_context(
                                                HighTorqueTemperatureMonitor(args.temperature_can, motor_ids)
                                            )
                                        except (OSError, ValueError) as error:
                                            temperature_note = f"测温接口 {args.temperature_can} 不可用：{error}"
                                if temperature_monitor is not None:
                                    if args.once:
                                        temperature_monitor.wait_first_sweep()
                                    temperatures, temperature_error = temperature_monitor.snapshot()
                                    if temperature_error:
                                        temperature_note = f"测温接口 {args.temperature_can} 读取失败：{temperature_error}"
                                    elif not temperatures:
                                        temperature_note = f"测温接口 {args.temperature_can} 暂无温度回包"
                                    else:
                                        temperature_note = None
                            if redraw:
                                print("\033[H\033[J", end="")
                            print(format_snapshot(snapshot, endpoint, temperatures, temperature_note), flush=True)
                            if args.once:
                                return 1 if args.temperature_can and not temperatures else 0
                            time.sleep(1 / args.hz)
            except OSError as error:
                now = time.monotonic()
                if observer is not None and observer.poll() is not None:
                    observer_log.seek(0, os.SEEK_END)
                    observer_log.seek(max(0, observer_log.tell() - 8192))
                    errors = observer_log.read().decode(errors="replace").splitlines()
                    observer_log.close()
                    observer_log = None
                    if observer.returncode in {0, 2}:
                        observer_detail = "等待读取控制会话的反馈"
                    else:
                        observer_detail = next(
                            (line for line in reversed(errors) if line.startswith("witd:")),
                            "失能采集未启动，请检查通信板是否连接及是否被占用",
                        )
                    observer = None
                    retry_observer_at = now + 2
                if (
                    args.endpoint is None and isinstance(error, ConnectionRefusedError)
                    and observer is None and now >= retry_observer_at
                ):
                    try:
                        command, environment = idle_observer_command(argv, address[1])
                        observer_log = tempfile.TemporaryFile()
                        observer = subprocess.Popen(
                            command, cwd=PROJECT_ROOT, env=environment,
                            stdin=subprocess.DEVNULL, stdout=observer_log,
                            stderr=subprocess.STDOUT, start_new_session=True,
                        )
                    except (OSError, RuntimeError, KeyError) as launch_error:
                        observer_detail = str(launch_error)
                        retry_observer_at = now + 2
                        if observer_log is not None:
                            observer_log.close()
                            observer_log = None
                message = f"等待电机反馈 ({endpoint})。\n{observer_detail}"
                if args.endpoint is not None:
                    message = f"连接 witd ({endpoint}) 失败：{error}"
                if args.once and (args.endpoint is not None or now >= deadline):
                    print(message, file=sys.stderr)
                    return 1
                if message != last_connection_message:
                    if redraw:
                        print("\033[H\033[J", end="")
                    print(message, flush=True)
                    last_connection_message = message
                time.sleep(0.25)
    except KeyboardInterrupt:
        return 0
    except (ValueError, KeyError, TypeError) as error:
        print(f"读取失败：{error}。请确认当前 witd 支持 TELEMETRY。", file=sys.stderr)
        return 1
    finally:
        if observer is not None and observer.poll() is None:
            observer.terminate()
            try:
                observer.wait(timeout=8)
            except subprocess.TimeoutExpired:
                observer.kill()
                observer.wait()
        if observer_log is not None:
            observer_log.close()
        if redraw:
            print("\033[?1049l", end="", flush=True)


if __name__ == "__main__":
    raise SystemExit(main())
