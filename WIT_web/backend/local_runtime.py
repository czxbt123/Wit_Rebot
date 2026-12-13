"""Optional lifecycle helper for starting a repository-built local witd."""

from __future__ import annotations

from pathlib import Path
import socket
import subprocess
import time

try:
    from wit_core.config.effective import (
        active_file,
        active_payload,
        payload_arguments,
        witd_environment,
    )
except ImportError:  # Source checkout without editable package installation.
    from WIT_core.wit_core.config.effective import (
        active_file,
        active_payload,
        payload_arguments,
        witd_environment,
    )


def _address(endpoint: str) -> tuple[str, int]:
    if ":" not in endpoint:
        raise ValueError("WITD 地址格式应为 host:port")
    host, port = endpoint.rsplit(":", 1)
    if host not in {"127.0.0.1", "localhost"}:
        raise ValueError("本地 Runtime 只允许连接本机 WITD")
    return host, int(port)


def _listening(endpoint: str, timeout: float = 0.3) -> bool:
    try:
        with socket.create_connection(_address(endpoint), timeout=timeout):
            return True
    except OSError:
        return False


class LocalRuntime:
    """Start witd when it is absent and stop only the process we started."""

    def __init__(
        self,
        repository: str | Path,
        endpoint: str = "127.0.0.1:8765",
    ):
        self.repository = Path(repository).expanduser().resolve()
        self.endpoint = endpoint
        self.process: subprocess.Popen | None = None

    def command(self) -> list[str]:
        _deployment_path, deployment = active_file("deployment", self.repository)
        runtime = deployment["runtime"]
        executable = self.repository / str(runtime["executable"])
        if not executable.is_file():
            raise FileNotFoundError(f"witd is not built: {executable}")
        host, port = _address(self.endpoint)
        transport = runtime.get("transport", {})
        backend = "high_torque" if transport.get("type") == "high_torque_sdk_serial" else "dm"
        command = [
            str(executable), "--serve", "--instance-id",
            str(active_file("instance", self.repository)[1].get("instance_id", "wit_rebot")),
            "--backend", backend, "--rpc-host", host, "--rpc-port", str(port),
        ]
        vendor_config = transport.get("vendor_config")
        if vendor_config:
            command += ["--vendor-config", str(self.repository / str(vendor_config))]
        _path, payload = active_payload(repository=self.repository)
        command += payload_arguments(payload)
        return command

    def start(self, timeout: float = 8.0) -> "LocalRuntime":
        if _listening(self.endpoint):
            return self
        log_root = self.repository / "logs" / "wit_web"
        log_root.mkdir(parents=True, exist_ok=True)
        environment = witd_environment(Path(self.command()[0]), self.repository)
        with (log_root / "witd.log").open("a", encoding="utf-8") as log:
            self.process = subprocess.Popen(
                self.command(), cwd=self.repository, env=environment,
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
            )
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.process.poll() is not None:
                raise RuntimeError(f"witd exited during startup; see {log.name}")
            if _listening(self.endpoint):
                return self
            time.sleep(0.1)
        self.stop()
        raise TimeoutError(f"witd did not become ready at {self.endpoint}")

    def stop(self) -> None:
        process, self.process = self.process, None
        if process is None or process.poll() is not None:
            return
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=2)

    def __enter__(self) -> "LocalRuntime":
        return self.start()

    def __exit__(self, _type, _value, _traceback) -> None:
        self.stop()
