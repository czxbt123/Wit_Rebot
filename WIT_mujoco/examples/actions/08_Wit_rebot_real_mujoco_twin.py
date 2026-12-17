#!/usr/bin/env python3
"""Run the real HT arm and a command-identical MuJoCo shadow together."""

from __future__ import annotations

import argparse
from collections import defaultdict
import csv
from datetime import datetime
import math
import os
from pathlib import Path
import socket
import subprocess
import sys
import time


ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
from WIT_commissioning.common.witd_launcher import deployment_executable

DEFAULT_WITD = deployment_executable("WIT_REBOT_HT_V1")


def _arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="真实机械臂为主反馈，MuJoCo接收同一电机命令并记录误差"
    )
    parser.add_argument("--mode", choices=("posvel", "mit"), default="posvel")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=9765)
    parser.add_argument("--headless", action="store_true", help="不打开MuJoCo窗口")
    parser.add_argument("--witd", type=Path, default=DEFAULT_WITD)
    parser.add_argument("--log", type=Path, help="真实/仿真逐关节比较CSV")
    return parser.parse_args()


def _wait_for_port(
    host: str, port: int, process: subprocess.Popen, timeout: float = 15.0
) -> None:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError(f"MuJoCo服务退出，返回码 {process.returncode}")
        try:
            with socket.create_connection((host, port), timeout=0.2):
                return
        except OSError:
            time.sleep(0.1)
    raise TimeoutError(f"等待MuJoCo服务超时：{host}:{port}")


def _print_summary(path: Path) -> None:
    if not path.is_file():
        print(f"未生成联调CSV：{path}")
        return
    samples: dict[int, list[float]] = defaultdict(list)
    with path.open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            motor_id = int(row["motor_id"])
            if (
                motor_id <= 6
                and int(row["real_status"]) == 1
                and int(row["sim_status"]) == 1
            ):
                samples[motor_id].append(float(row["position_error_rad"]))
    if any(not samples[joint] for joint in range(1, 7)):
        print("联调CSV缺少完整的J1-J6有效样本。")
        return
    all_errors: list[float] = []
    print("\n真实机械臂 - MuJoCo 关节位置差：")
    for joint in range(1, 7):
        errors = samples[joint]
        all_errors.extend(errors)
        rms = math.sqrt(sum(value * value for value in errors) / len(errors))
        print(
            f"  J{joint}: RMS={rms:.6f} rad, "
            f"max={max(abs(value) for value in errors):.6f} rad"
        )
    total_rms = math.sqrt(
        sum(value * value for value in all_errors) / len(all_errors)
    )
    print(f"  六轴综合RMS={total_rms:.6f} rad")
    print(f"  CSV：{path}")


def main() -> int:
    args = _arguments()
    witd = args.witd.expanduser().resolve()
    if not witd.is_file():
        raise FileNotFoundError(
            f"找不到witd：{witd}\n"
            "请先执行 ./Wit_Rebot_setup.sh runtime"
        )
    log = args.log or (
        ROOT
        / "logs/witd/wit_rebot_ht"
        / f"real_mujoco_{args.mode}_{datetime.now():%Y%m%d_%H%M%S}.csv"
    )
    log = log.expanduser().resolve()
    log.parent.mkdir(parents=True, exist_ok=True)

    environment = os.environ.copy()
    package_path = str(ROOT / "WIT_mujoco")
    existing = environment.get("PYTHONPATH")
    environment["PYTHONPATH"] = (
        package_path if not existing else package_path + os.pathsep + existing
    )
    environment["WIT_CONSOLE_VERBOSE"] = "1"
    server_command = [
        sys.executable,
        "-m",
        "wit_mujoco",
        "serve",
        "--product",
        "wit_rebot_ht_v1",
        "--host",
        args.host,
        "--port",
        str(args.port),
        "--headless" if args.headless else "--viewer",
    ]
    print("启动MuJoCo影子：", " ".join(server_command), flush=True)
    server = subprocess.Popen(server_command, cwd=ROOT, env=environment)
    try:
        _wait_for_port(args.host, args.port, server)
        witd_command = [
            str(witd),
            "--kinematics-console",
            "--shadow-simulator",
            f"mujoco@{args.host}:{args.port}",
            "--shadow-log",
            str(log),
            "--control-mode",
            args.mode,
            "--rate-hz",
            "200",
            "--confirm-kinematics-console",
            "--safe-home-on-exit",
            "--move-duration-s",
            "4.0",
            "--settle-s",
            "0.2",
            "--console-settle-timeout-s",
            "3.0",
            "--joint-velocity-limits",
            "1,1,1,1,1,1",
        ]
        if args.mode == "posvel":
            witd_command += [
                "--posvel-jerk-limited-trajectory",
                "--posvel-minimum-duration-s",
                "0.5",
                "--posvel-trajectory-velocity-limits",
                "1,1,1,1,1,1",
                "--posvel-max-accelerations",
                "2,2,2,2,2,2",
                "--posvel-max-jerks",
                "8,8,8,8,8,8",
            ]
        print("\n实机 + MuJoCo 联调模式", flush=True)
        print("真实反馈负责控制与安全；MuJoCo反馈只写入：", log, flush=True)
        print("MuJoCo故障不会替代真实反馈。机械臂会真实运动。\n", flush=True)
        return_code = subprocess.call(witd_command, cwd=ROOT, env=environment)
        _print_summary(log)
        return return_code
    finally:
        if server.poll() is None:
            server.terminate()
            try:
                server.wait(timeout=5)
            except subprocess.TimeoutExpired:
                server.kill()
                server.wait(timeout=2)


if __name__ == "__main__":
    raise SystemExit(main())
