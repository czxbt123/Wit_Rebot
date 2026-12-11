"""Stable Python client for the hardware-owning C++ witd process."""

from __future__ import annotations

from dataclasses import dataclass
import json
import socket
import threading
import time
from typing import Any, Iterable


PROTOCOL = "WIT_RPC/1"


class WitRebotError(RuntimeError):
    """A connection, protocol, safety or runtime request failed."""


@dataclass(frozen=True)
class RobotState:
    runtime_state: str
    backend: str
    fault: str
    motors: tuple[dict[str, Any], ...]
    task: dict[str, Any]

    def motor(self, motor_id: int) -> dict[str, Any]:
        for motor in self.motors:
            if int(motor.get("motor_id", -1)) == int(motor_id):
                return dict(motor)
        raise KeyError(f"motor {motor_id} is not present in the runtime snapshot")


class WitRebotClient:
    """Connect applications and demos to one local WIT_RPC/1 runtime.

    The SDK never opens CAN or serial devices. It can coexist with Web and
    ROS as a client, while witd remains the only hardware owner.
    """

    def __init__(self, endpoint: str = "127.0.0.1:8765", timeout: float = 3.0):
        self.endpoint = endpoint
        self.timeout = float(timeout)
        self.metadata: dict[str, Any] = {}
        self._socket: socket.socket | None = None
        self._reader = None
        self._writer = None
        self._lock = threading.RLock()

    @property
    def connected(self) -> bool:
        return self._socket is not None

    @staticmethod
    def _address(endpoint: str) -> tuple[str, int]:
        if ":" not in endpoint:
            raise ValueError("endpoint must use HOST:PORT")
        host, port_text = endpoint.rsplit(":", 1)
        if host not in {"127.0.0.1", "localhost"}:
            raise ValueError("witd is a local hardware service; use 127.0.0.1")
        port = int(port_text)
        if not 1 <= port <= 65535:
            raise ValueError("endpoint port must be in 1..65535")
        return host, port

    def connect(self) -> "WitRebotClient":
        if self.connected:
            return self
        host, port = self._address(self.endpoint)
        sock = socket.create_connection((host, port), timeout=self.timeout)
        sock.settimeout(self.timeout)
        self._socket = sock
        self._reader = sock.makefile("r", encoding="utf-8", newline="\n")
        self._writer = sock.makefile("w", encoding="utf-8", newline="\n")
        try:
            hello = self.request("HELLO")
            if hello.get("service") != "witd" or hello.get("protocol") != PROTOCOL:
                raise WitRebotError("endpoint is not a WIT_RPC/1 witd service")
            self.metadata = dict(hello)
        except Exception:
            self.close()
            raise
        return self

    def close(self) -> None:
        sock, self._socket = self._socket, None
        for stream_name in ("_reader", "_writer"):
            stream = getattr(self, stream_name)
            setattr(self, stream_name, None)
            if stream is not None:
                try:
                    stream.close()
                except OSError:
                    pass
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            sock.close()

    disconnect = close

    def __enter__(self) -> "WitRebotClient":
        return self.connect()

    def __exit__(self, _type, _value, _traceback) -> None:
        self.close()

    def request(self, command: str) -> dict[str, Any]:
        with self._lock:
            if not self._socket or not self._reader or not self._writer:
                raise WitRebotError("not connected to witd")
            try:
                self._writer.write(command.strip() + "\n")
                self._writer.flush()
                line = self._reader.readline()
            except OSError as error:
                self.close()
                raise WitRebotError(f"witd transport failed: {error}") from error
            if not line:
                self.close()
                raise WitRebotError("witd disconnected")
            try:
                response = json.loads(line)
            except json.JSONDecodeError as error:
                raise WitRebotError("witd returned invalid JSON") from error
            if not response.get("ok"):
                raise WitRebotError(str(response.get("error") or "witd rejected the request"))
            return response

    @staticmethod
    def _state(response: dict[str, Any]) -> RobotState:
        return RobotState(
            runtime_state=str(response.get("state", "unknown")),
            backend=str(response.get("backend", "")),
            fault=str(response.get("fault", "")),
            motors=tuple(dict(value) for value in response.get("motors", ())),
            task=dict(response.get("task") or {}),
        )

    def state(self, telemetry: bool = False) -> RobotState:
        return self._state(self.request("TELEMETRY" if telemetry else "SNAPSHOT"))

    def scan(self, start_id: int = 1, end_id: int = 7, timeout_ms: int = 300) -> RobotState:
        return self._state(self.request(f"SCAN {int(start_id)} {int(end_id)} {int(timeout_ms)}"))

    def enable_hold(self, velocity_limit: float = 0.2, *, safety_confirmed: bool = False) -> RobotState:
        if not safety_confirmed:
            raise WitRebotError("enable_hold requires safety_confirmed=True")
        return self._state(self.request(f"HOLD {float(velocity_limit):.12g}"))

    def release(self) -> RobotState:
        return self._state(self.request("RELEASE"))

    def disable(self) -> RobotState:
        return self._state(self.request("EXIT disable"))

    def home(self, velocity_limit: float = 0.2, *, safety_confirmed: bool = False) -> RobotState:
        if not safety_confirmed:
            raise WitRebotError("home requires safety_confirmed=True")
        return self._state(self.request(f"EXIT home {float(velocity_limit):.12g}"))

    def prepare_joint(self, motor_id: int, mode: str = "pos_vel") -> dict[str, Any]:
        if mode not in {"pos_vel", "mit", "velocity"}:
            raise ValueError("mode must be pos_vel, mit or velocity")
        return dict(self.request(f"PREPARE {int(motor_id)} {mode}")["motor"])

    def command_joint(self, motor_id: int, action: str, velocity_limit: float = 0.2) -> dict[str, Any]:
        return dict(self.request(
            f"COMMAND {int(motor_id)} {action} {float(velocity_limit):.12g}"
        )["motor"])

    def move_joint(
        self, motor_id: int, position: float, *, mode: str = "pos_vel",
        velocity: float = 0.0, velocity_limit: float = 0.2,
        kp: float = 0.0, kd: float = 0.0, torque: float = 0.0,
    ) -> dict[str, Any]:
        command = (
            f"MOVE {int(motor_id)} {mode} {float(position):.12g} "
            f"{float(velocity):.12g} {float(velocity_limit):.12g} "
            f"{float(kp):.12g} {float(kd):.12g} {float(torque):.12g}"
        )
        return dict(self.request(command)["motor"])

    def move_joints_posvel(
        self, positions: Iterable[float], velocity_limits: float | Iterable[float] = 0.2,
    ) -> None:
        q = tuple(float(value) for value in positions)
        if len(q) != 6:
            raise ValueError("positions must contain J1..J6")
        if isinstance(velocity_limits, (int, float)):
            limits = (float(velocity_limits),) * 6
        else:
            limits = tuple(float(value) for value in velocity_limits)
        if len(limits) != 6:
            raise ValueError("velocity_limits must contain J1..J6")
        values = " ".join(f"{value:.12g}" for value in (*q, *limits))
        self.request(f"MOVE_ARM_POSVEL {values}")

    def move_joints_mit(
        self,
        positions: Iterable[float],
        kp: Iterable[float],
        kd: Iterable[float],
    ) -> None:
        """Latch one synchronized J1..J6 MIT target."""
        q = tuple(float(value) for value in positions)
        gains_kp = tuple(float(value) for value in kp)
        gains_kd = tuple(float(value) for value in kd)
        if len(q) != 6 or len(gains_kp) != 6 or len(gains_kd) != 6:
            raise ValueError("positions, kp and kd must each contain J1..J6")
        values = " ".join(
            f"{value:.12g}" for value in (*q, *gains_kp, *gains_kd)
        )
        self.request(f"MOVE_ARM_MIT {values}")

    def start_gravity(
        self, mode: str = "damped", joints: Iterable[int] = range(1, 7),
        *, record_csv: bool = False,
    ) -> RobotState:
        if mode not in {"free", "damped", "velocity_lock"}:
            raise ValueError("gravity mode must be free, damped or velocity_lock")
        ids = tuple(int(value) for value in joints)
        if not ids or any(value not in range(1, 7) for value in ids):
            raise ValueError("gravity joints must be a non-empty subset of J1..J6")
        selected = ",".join(str(value) for value in ids)
        return self._state(self.request(
            f"DEMO START GRAVITY {mode} {selected} {1 if record_csv else 0}"
        ))

    def stop_demo(self, *, home: bool = False) -> RobotState:
        return self._state(self.request(f"DEMO STOP {'home' if home else 'disable'}"))

    def grasp(self, mode: str = "soft", minimum_travel: float = 0.05) -> dict[str, Any]:
        if mode not in {"soft", "standard"}:
            raise ValueError("grasp mode must be soft or standard")
        return dict(self.request(
            f"GRIPPER GRASP START {mode} {float(minimum_travel):.12g}"
        )["gripper"])

    def grasp_status(self) -> dict[str, Any]:
        return dict(self.request("GRIPPER GRASP STATUS")["gripper"])

    def wait_for_grasp(self, timeout: float = 5.0, poll_interval: float = 0.05) -> dict[str, Any]:
        deadline = time.monotonic() + float(timeout)
        while time.monotonic() < deadline:
            status = self.grasp_status()
            if not status.get("active"):
                return status
            time.sleep(poll_interval)
        self.request("GRIPPER GRASP STOP")
        raise TimeoutError("gripper grasp did not finish before timeout")
