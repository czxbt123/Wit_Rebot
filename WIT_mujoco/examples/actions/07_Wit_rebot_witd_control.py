#!/usr/bin/env python3
"""用真实 witd 控制链路驱动 MuJoCo，不访问任何串口/CAN。"""

from __future__ import annotations

import argparse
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
        description="启动 MuJoCo motor bridge，并进入现有 witd 运动学控制台"
    )
    parser.add_argument("--mode", choices=("posvel", "mit"), default="posvel")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=9765)
    parser.add_argument("--headless", action="store_true", help="不打开 MuJoCo 窗口")
    parser.add_argument("--witd", type=Path, default=DEFAULT_WITD)
    return parser.parse_args()


def _wait_for_port(host: str, port: int, process: subprocess.Popen, timeout: float = 15.0) -> None:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError(f"MuJoCo service exited with code {process.returncode}")
        try:
            with socket.create_connection((host, port), timeout=0.2):
                return
        except OSError:
            time.sleep(0.1)
    raise TimeoutError(f"timed out waiting for MuJoCo service {host}:{port}")


def main() -> int:
    args = _arguments()
    witd = args.witd.expanduser().resolve()
    if not witd.is_file():
        raise FileNotFoundError(
            f"witd not found: {witd}\n"
            "Build the Panthera target first: ./Wit_Rebot_setup.sh runtime"
        )

    environment = os.environ.copy()
    package_path = str(ROOT / "WIT_mujoco")
    existing = environment.get("PYTHONPATH")
    environment["PYTHONPATH"] = package_path if not existing else package_path + os.pathsep + existing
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
    print("Starting MuJoCo:", " ".join(server_command), flush=True)
    server = subprocess.Popen(server_command, cwd=ROOT, env=environment)
    try:
        _wait_for_port(args.host, args.port, server)
        witd_command = [
            str(witd),
            "--kinematics-console",
            "--mujoco",
            f"{args.host}:{args.port}",
            "--control-mode",
            args.mode,
            "--rate-hz",
            "200",
            "--confirm-kinematics-console",
            "--safe-home-on-exit",
            "--move-duration-s",
            "1.0",
            "--settle-s",
            "0.2",
            "--console-settle-timeout-s",
            "1.5",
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
        else:
            # Real-arm direction biases identify asymmetric friction.  The
            # ideal MuJoCo joints do not contain that measured friction yet.
            witd_command += [
                "--mit-tau-scales",
                "1,1,1,1,1,1",
                "--mit-negative-direction-biases",
                "0,0,0,0,0,0",
                "--mit-positive-direction-biases",
                "0,0,0,0,0,0",
            ]
        print("Starting witd:", " ".join(witd_command), flush=True)
        print("This session uses MuJoCo only; no serial/CAN device is opened.", flush=True)
        return subprocess.call(witd_command, cwd=ROOT, env=environment)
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
