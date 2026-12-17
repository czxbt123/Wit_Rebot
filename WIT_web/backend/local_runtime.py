"""Launch only the selected HT runtime, and only stop our own idle process."""

from __future__ import annotations

import json
import os
from pathlib import Path
import secrets
import socket
import subprocess
import sys
import time

from _monorepo import add_shared_packages

add_shared_packages()

from WIT_commissioning.common import witd_launcher as launcher


def _address(endpoint: str) -> tuple[str, int]:
    host, _, port = endpoint.rpartition(":")
    if host not in {"127.0.0.1", "localhost"} or not port.isdecimal() or not 1 <= int(port) <= 65535:
        raise ValueError("本地 Runtime 只允许本机地址和有效端口")
    return "127.0.0.1", int(port)


def _listening(endpoint: str, timeout: float = 0.3) -> bool:
    try:
        with socket.create_connection(_address(endpoint), timeout=timeout):
            return True
    except ConnectionRefusedError:
        return False


def _payload_arguments(repository: Path) -> list[str]:
    # Combining optional parts requires Pinocchio. Keep its ABI out of the Web venv.
    python = repository / "miniforge3/envs/wit-rebot/bin/python"
    if sys.platform == "win32" or not python.is_file() or python == Path(sys.executable):
        return launcher.payload_arguments(launcher.active_payload()[1])
    result = subprocess.run(
        [str(python), "-c",
         "import json\n"
         "from WIT_commissioning.common.witd_launcher import active_payload, payload_arguments\n"
         "print(json.dumps(payload_arguments(active_payload()[1])))"],
        cwd=repository, timeout=15, text=True, capture_output=True,
    )
    if result.returncode:
        raise RuntimeError(f"HT 配件负载计算失败，{result.stderr.strip()}")
    return json.loads(result.stdout)


class LocalRuntime:
    def __init__(self, repository: str | Path, endpoint: str = "127.0.0.1:8765"):
        self.repository = Path(repository).expanduser().resolve()
        self.endpoint = endpoint
        self.process: subprocess.Popen | None = None
        self._owner_token = ""

    def command(self) -> list[str]:
        host, port = _address(self.endpoint)
        if self.repository != launcher.PROJECT_ROOT:
            raise ValueError("Web 和控制器必须使用同一个工程目录")
        if launcher.active_profile()["product"] != "WIT_REBOT_HT_V1":
            raise ValueError("Web 本机启动仅支持 WIT_REBOT_HT_V1")
        if launcher.active_file("robot_profile")[1]["robot_model"] != "WIT_REBOT_HT_V1":
            raise ValueError("活动机器人配置与 HT 产品不匹配")
        if sys.platform == "win32":
            deployment = launcher.load_yaml(self.repository / "configs/deployments/Wit_Rebot_HT_windows.yaml")
        else:
            deployment = launcher.active_file("deployment")[1]
        runtime = deployment["runtime"]
        transport = runtime["transport"]
        if transport["type"] != "high_torque_sdk_serial":
            raise ValueError("当前部署未选择 HT 传输")
        executable = launcher.verify_witd(runtime["executable"])
        return [
            str(executable), "--serve", "--instance-id", "wit_rebot_ht_arm",
            "--backend", "high_torque", "--rpc-host", host, "--rpc-port", str(port),
            "--vendor-config", str(self.repository / transport["vendor_config"]),
            *_payload_arguments(self.repository),
        ]

    def start(self, endpoint: str | None = None, timeout: float = 8.0) -> "LocalRuntime":
        if os.environ.get("WTZN_WEB_ONLY") == "1":
            raise RuntimeError("轻量模式只连接已启动的 witd，请先启动本机服务")
        endpoint = endpoint or self.endpoint
        if _address(endpoint)[1] != 8765:
            raise RuntimeError("自定义端口仅连接已有服务，不会自动启动实机 witd")
        if _listening(endpoint):
            return self
        if self.process is not None and self.process.poll() is None:
            raise RuntimeError(f"已有 Web 管理的 witd 进程，请检查 {self.endpoint}")
        self.endpoint = endpoint
        command = self.command()
        log_root = self.repository / "logs" / "wit_web"
        log_root.mkdir(parents=True, exist_ok=True)
        environment = launcher.witd_environment(Path(command[0]))
        self._owner_token = secrets.token_hex(32)
        environment["WITD_WEB_OWNER_TOKEN"] = self._owner_token
        with (log_root / "witd.log").open("a", encoding="utf-8") as log:
            self.process = subprocess.Popen(
                command, cwd=self.repository, env=environment,
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
            )
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.process.poll() is not None:
                raise RuntimeError(f"witd 启动失败，请查看 {log.name}")
            if _listening(self.endpoint):
                return self
            time.sleep(0.1)
        raise TimeoutError(f"witd 尚未就绪，保留进程，请检查 {log.name}")

    def stop(self) -> None:
        """witd validates ownership and idle state atomically, never force a stop."""
        if self.process is None or self.process.poll() is not None:
            return
        with socket.create_connection(_address(self.endpoint), timeout=2.0) as sock:
            sock.sendall(f"SHUTDOWN_IDLE {self._owner_token}\n".encode("ascii"))
            with sock.makefile("rb") as reply:
                response = json.loads(reply.readline(65536))
        if response.get("ok") is not True or response.get("state") != "stopping":
            raise RuntimeError("witd 未确认空闲，已保留进程。请先受控退出并确认失能")
        try:
            self.process.wait(timeout=5)
        except subprocess.TimeoutExpired as exc:
            raise RuntimeError("witd 尚未退出，已保留进程") from exc
        self.process = None
        self._owner_token = ""

    def prepare_configuration_change(self) -> None:
        self.stop()
        if _listening(self.endpoint):
            raise RuntimeError("本机 witd 仍在运行，请先停止再更换配件")
