"""Optional lifecycle helper for starting a repository-built local witd."""

from __future__ import annotations

import os
from pathlib import Path
import subprocess
import sys
import time

import yaml

from .client import WitRebotClient


class LocalRuntime:
    """Start witd when it is absent and stop only the process we started."""

    def __init__(
        self,
        repository: str | Path,
        endpoint: str = "127.0.0.1:8765",
        accessory_config: str | Path | None = None,
    ):
        self.repository = Path(repository).expanduser().resolve()
        self.endpoint = endpoint
        self.accessory_config = (
            Path(accessory_config).expanduser().resolve() if accessory_config else None
        )
        self.process: subprocess.Popen | None = None

    def _load(self, relative: str) -> dict:
        value = yaml.safe_load((self.repository / relative).read_text(encoding="utf-8")) or {}
        if not isinstance(value, dict):
            raise RuntimeError(f"{relative} must contain a YAML mapping")
        return value

    def command(self) -> list[str]:
        active = self._load("configs/active.yaml")
        deployment = self._load(str(active["deployment"]))
        runtime = deployment["runtime"]
        executable = self.repository / str(runtime["executable"])
        if not executable.is_file():
            raise FileNotFoundError(f"witd is not built: {executable}")
        host, port = WitRebotClient._address(self.endpoint)
        transport = runtime.get("transport", {})
        backend = "high_torque" if transport.get("type") == "high_torque_sdk_serial" else "dm"
        command = [
            str(executable), "--serve", "--instance-id", "wit_rebot",
            "--backend", backend, "--rpc-host", host, "--rpc-port", str(port),
        ]
        vendor_config = transport.get("vendor_config")
        if vendor_config:
            command += ["--vendor-config", str(self.repository / str(vendor_config))]
        if self.accessory_config is not None:
            selection = yaml.safe_load(
                self.accessory_config.read_text(encoding="utf-8")
            ) or {}
            if not isinstance(selection, dict):
                raise RuntimeError(f"{self.accessory_config} must contain a YAML mapping")
            source_repository = Path(__file__).resolve().parents[2]
            for root in (self.repository, source_repository):
                repository_text = str(root)
                if repository_text not in sys.path:
                    sys.path.insert(0, repository_text)
            from WIT_commissioning.common.witd_launcher import active_payload

            _path, payload = active_payload(accessory_selection=selection)
            command += [
                "--payload-frame", str(payload["frame"]),
                "--payload-mass-kg", str(payload["mass_kg"]),
                "--payload-com-m", ",".join(map(str, payload["center_of_mass_m"])),
                "--payload-inertia-kg-m2", ",".join(
                    str(value) for row in payload["inertia_kg_m2"] for value in row
                ),
            ]
        return command

    def start(self, timeout: float = 8.0) -> "LocalRuntime":
        probe = WitRebotClient(self.endpoint, timeout=0.3)
        try:
            probe.connect().close()
            return self
        except (OSError, RuntimeError):
            pass
        log_root = self.repository / "logs" / "wit_sdk"
        log_root.mkdir(parents=True, exist_ok=True)
        environment = os.environ.copy()
        # A source checkout contains the authoritative loader isolation for
        # the HT SDK and the C++ Pinocchio build.  Reuse it when available;
        # an installed standalone SDK still works with system libraries.
        repository_text = str(self.repository)
        if repository_text not in sys.path:
            sys.path.insert(0, repository_text)
        try:
            from WIT_commissioning.common.witd_launcher import witd_environment

            environment = witd_environment(Path(self.command()[0]))
        except (ImportError, RuntimeError):
            pass
        with (log_root / "witd.log").open("a", encoding="utf-8") as log:
            self.process = subprocess.Popen(
                self.command(), cwd=self.repository, env=environment,
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
            )
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.process.poll() is not None:
                raise RuntimeError(f"witd exited during startup; see {log.name}")
            try:
                probe.connect().close()
                return self
            except (OSError, RuntimeError):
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
