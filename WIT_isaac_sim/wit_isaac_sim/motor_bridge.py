"""WIT_SIMULATOR/1 endpoint and drive model for Isaac Sim."""

from __future__ import annotations

import json
import socket
import threading
from typing import Any, Callable

import numpy as np

PROTOCOL_NAME = "WIT_SIMULATOR/1"
SCHEMA_VERSION = 1


class MotorModel:
    def __init__(
        self,
        position_stiffness: np.ndarray | tuple[float, ...] | list[float] | None = None,
        position_damping: np.ndarray | tuple[float, ...] | list[float] | None = None,
    ) -> None:
        self.lock = threading.RLock()
        self.commands: dict[int, dict[str, Any]] = {}
        self.enabled = np.zeros(7, dtype=bool)
        self.reference = np.zeros(7, dtype=float)
        # Isaac must use the PD baseline declared by its product profile.  The
        # old MuJoCo compliance fit is not transferable to PhysX, especially
        # on the low-inertia wrist where it can excite a hard-speed fault.
        self.posvel_kp = np.asarray(
            position_stiffness
            if position_stiffness is not None
            else [500.0, 1500.0, 1000.0, 150.0, 80.0, 50.0],
            dtype=float,
        )
        self.posvel_kd = np.asarray(
            position_damping
            if position_damping is not None
            else [60.0, 96.0, 76.0, 18.0, 10.0, 7.0],
            dtype=float,
        )
        if self.posvel_kp.shape != (6,) or self.posvel_kd.shape != (6,):
            raise ValueError("Isaac POS_VEL gains must contain J1-J6")
        if np.any(self.posvel_kp < 0.0) or np.any(self.posvel_kd < 0.0):
            raise ValueError("Isaac POS_VEL gains cannot be negative")
        self.velocity_kp = np.asarray([4.0, 6.0, 6.0, 3.5, 2.5, 2.0])

    def update(self, raw_commands: list[dict[str, Any]], measured: np.ndarray) -> None:
        if not raw_commands:
            raise ValueError("motor_exchange requires a non-empty commands array")
        seen: set[int] = set()
        with self.lock:
            for raw in raw_commands:
                motor_id = int(raw["id"])
                if not 1 <= motor_id <= 7 or motor_id in seen:
                    raise ValueError(f"invalid or duplicate Isaac motor id {motor_id}")
                seen.add(motor_id)
                mode = str(raw.get("mode", "disabled"))
                if mode not in {"disabled", "mit", "position_velocity", "velocity"}:
                    raise ValueError(f"unsupported Isaac motor mode {mode!r}")
                command = {
                    "enabled": bool(raw.get("enabled", False)),
                    "mode": mode,
                    "position": float(raw.get("position", 0.0)),
                    "velocity": float(raw.get("velocity", 0.0)),
                    "kp": float(raw.get("kp", 0.0)),
                    "kd": float(raw.get("kd", 0.0)),
                    "torque_ff": float(raw.get("torque_ff", 0.0)),
                    "torque_limit": abs(float(raw.get("torque_limit", np.inf))),
                }
                values = [command[key] for key in ("position", "velocity", "kp", "kd", "torque_ff", "torque_limit")]
                if not np.all(np.isfinite(values)) or command["kp"] < 0 or command["kd"] < 0 or command["torque_limit"] <= 0:
                    raise ValueError(f"motor J{motor_id} command contains invalid values")
                previous = self.commands.get(motor_id)
                self.commands[motor_id] = command
                self.enabled[motor_id - 1] = command["enabled"]
                if motor_id <= 6 and mode == "position_velocity" and (previous is None or previous["mode"] != mode):
                    self.reference[motor_id - 1] = measured[motor_id - 1]

    def step(self, q: np.ndarray, dq: np.ndarray, dt: float) -> tuple[np.ndarray, float | None]:
        torque = np.zeros(6, dtype=float)
        gripper = None
        with self.lock:
            for index in range(6):
                command = self.commands.get(index + 1)
                if command is None or not self.enabled[index] or command["mode"] == "disabled":
                    continue
                if command["mode"] == "mit":
                    value = command["kp"] * (command["position"] - q[index])
                    value += command["kd"] * (command["velocity"] - dq[index]) + command["torque_ff"]
                elif command["mode"] == "position_velocity":
                    delta = command["position"] - self.reference[index]
                    speed = abs(command["velocity"])
                    self.reference[index] += float(np.clip(delta, -speed * dt, speed * dt))
                    value = self.posvel_kp[index] * (self.reference[index] - q[index]) - self.posvel_kd[index] * dq[index]
                else:
                    value = self.velocity_kp[index] * (command["velocity"] - dq[index])
                torque[index] = np.clip(value, -command["torque_limit"], command["torque_limit"])
            command = self.commands.get(7)
            if command is not None and self.enabled[6] and command["mode"] != "disabled":
                gripper = 0.02 * float(np.clip(command["position"], 0.0, 2.0))
        return torque, gripper

    def statuses(self) -> list[int]:
        with self.lock:
            return [int(value) for value in self.enabled]

    def arm_drive_state(self) -> tuple[np.ndarray, tuple[str, ...], np.ndarray]:
        """Return an atomic snapshot used to select Isaac drive semantics."""
        with self.lock:
            modes = tuple(
                str(self.commands.get(index + 1, {}).get("mode", "disabled"))
                for index in range(6)
            )
            return self.enabled[:6].copy(), modes, self.reference[:6].copy()

    def arm_commands_snapshot(self) -> dict[str, np.ndarray]:
        """Return numeric J1-J6 command fields without exposing mutable state."""
        fields = ("position", "velocity", "kp", "kd", "torque_ff")
        with self.lock:
            return {
                field: np.asarray(
                    [
                        float(self.commands.get(index + 1, {}).get(field, 0.0))
                        for index in range(6)
                    ],
                    dtype=float,
                )
                for field in fields
            }


class MotorServer:
    def __init__(self, host: str, port: int, product_id: str, handler: Callable[[dict[str, Any]], dict[str, Any]]) -> None:
        if host not in {"127.0.0.1", "localhost"}:
            raise ValueError("Isaac motor bridge is restricted to localhost")
        self.host, self.port, self.product_id, self.handler = host, port, product_id, handler
        self.stop_event = threading.Event()
        self.socket: socket.socket | None = None
        self.thread: threading.Thread | None = None

    def start(self) -> None:
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.socket.bind((self.host, self.port))
        self.socket.listen(8)
        self.socket.settimeout(0.5)
        self.thread = threading.Thread(target=self._accept, daemon=True)
        self.thread.start()

    def stop(self) -> None:
        self.stop_event.set()
        if self.socket is not None:
            self.socket.close()
        if self.thread is not None:
            self.thread.join(timeout=2.0)

    def _accept(self) -> None:
        while not self.stop_event.is_set():
            try:
                assert self.socket is not None
                connection, _ = self.socket.accept()
            except (OSError, socket.timeout):
                continue
            threading.Thread(target=self._connection, args=(connection,), daemon=True).start()

    def _connection(self, connection: socket.socket) -> None:
        with connection:
            connection.settimeout(6.0)
            source = connection.makefile("r", encoding="utf-8")
            while not self.stop_event.is_set():
                try:
                    line = source.readline(1_000_001)
                    if not line:
                        return
                    request = json.loads(line)
                    if request.get("schema_version") != SCHEMA_VERSION:
                        raise ValueError("unsupported schema_version")
                    if request.get("product_id") != self.product_id:
                        raise ValueError("product_id does not match Isaac model")
                    if request.get("command") == "hello":
                        payload = {"protocol": PROTOCOL_NAME, "schema_version": 1, "product_id": self.product_id, "motor_count": 7}
                    else:
                        payload = self.handler(request)
                    response = {"ok": True, **payload}
                except Exception as exc:
                    response = {"ok": False, "error": str(exc)}
                connection.sendall((json.dumps(response, separators=(",", ":")) + "\n").encode())
