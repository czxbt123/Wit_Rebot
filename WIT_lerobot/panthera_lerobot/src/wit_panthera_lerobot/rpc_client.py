"""Persistent client for the line-oriented WIT_RPC/1 protocol."""

from __future__ import annotations

import json
import math
import socket
import threading
from collections.abc import Sequence
from typing import Any


class WitRpcError(RuntimeError):
    pass


class WitRpcConnectionError(WitRpcError):
    pass


class WitRpcRejectedError(WitRpcError):
    pass


class WitRpcClient:
    def __init__(self, host: str, port: int, *, timeout_s: float = 0.5,
                 expected_instance_id: str | None = None, maximum_response_bytes: int = 1_048_576):
        if not host or not 1 <= int(port) <= 65535 or timeout_s <= 0:
            raise ValueError("invalid RPC endpoint or timeout")
        self.host, self.port, self.timeout_s = host, int(port), float(timeout_s)
        self.expected_instance_id = expected_instance_id or None
        self.maximum_response_bytes = int(maximum_response_bytes)
        if self.maximum_response_bytes <= 0:
            raise ValueError("maximum_response_bytes must be positive")
        self._socket: socket.socket | None = None
        self._receive_buffer = bytearray()
        self._lock = threading.RLock()
        self.features: frozenset[str] = frozenset()

    @property
    def is_connected(self) -> bool:
        return self._socket is not None

    def connect(self) -> dict[str, Any]:
        with self._lock:
            if self._socket is not None:
                raise WitRpcConnectionError("RPC client is already connected")
            try:
                self._socket = socket.create_connection((self.host, self.port), timeout=self.timeout_s)
                self._socket.settimeout(self.timeout_s)
                self._socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                hello = self.request("HELLO")
                if hello.get("service") != "witd" or hello.get("protocol") != "WIT_RPC/1":
                    raise WitRpcConnectionError("peer is not a WIT_RPC/1 witd service")
                if self.expected_instance_id and hello.get("instance_id") != self.expected_instance_id:
                    actual = hello.get("instance_id")
                    raise WitRpcConnectionError(
                        f"expected witd instance {self.expected_instance_id!r}, got {actual!r}"
                    )
                raw_features = hello.get("features", [])
                if not isinstance(raw_features, list) or not all(
                    isinstance(value, str) for value in raw_features
                ):
                    raise WitRpcConnectionError("witd HELLO features field is invalid")
                self.features = frozenset(raw_features)
                return hello
            except OSError as error:
                self.close()
                message = f"cannot connect to witd at {self.host}:{self.port}: {error}"
                raise WitRpcConnectionError(message) from error
            except Exception:
                self.close()
                raise

    def close(self) -> None:
        with self._lock:
            sock, self._socket = self._socket, None
            self._receive_buffer.clear()
            self.features = frozenset()
            if sock is not None:
                try:
                    sock.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
                sock.close()

    def require_feature(self, feature: str) -> None:
        if feature not in self.features:
            raise WitRpcConnectionError(
                f"witd does not advertise required feature {feature!r}; rebuild and restart witd"
            )

    def request(self, command: str) -> dict[str, Any]:
        if not command or "\n" in command or "\r" in command:
            raise ValueError("RPC command must be one non-empty line")
        with self._lock:
            if self._socket is None:
                raise WitRpcConnectionError("RPC client is not connected")
            try:
                self._socket.sendall(command.encode() + b"\n")
                response = json.loads(self._read_response_line())
            except (OSError, UnicodeDecodeError, json.JSONDecodeError, WitRpcConnectionError) as error:
                self.close()
                if isinstance(error, WitRpcConnectionError):
                    raise
                raise WitRpcConnectionError(f"WIT_RPC request failed: {error}") from error
            if not isinstance(response, dict):
                self.close()
                raise WitRpcConnectionError("WIT_RPC response is not a JSON object")
            if response.get("ok") is not True:
                raise WitRpcRejectedError(str(response.get("error", "witd rejected the request")))
            return response

    def _read_response_line(self) -> str:
        assert self._socket is not None
        while b"\n" not in self._receive_buffer:
            chunk = self._socket.recv(4096)
            if not chunk:
                raise WitRpcConnectionError("witd closed the RPC connection")
            self._receive_buffer.extend(chunk)
            if len(self._receive_buffer) > self.maximum_response_bytes:
                raise WitRpcConnectionError("witd response exceeded the configured size limit")
        line, _, remainder = self._receive_buffer.partition(b"\n")
        self._receive_buffer[:] = remainder
        return line.removesuffix(b"\r").decode()

    def telemetry(self) -> dict[str, Any]:
        return self.request("TELEMETRY")

    def snapshot(self) -> dict[str, Any]:
        return self.request("SNAPSHOT")

    def start_gravity(self, mode="damped", motor_ids: Sequence[int] = (1, 2, 3, 4, 5, 6), csv=False):
        if mode not in {"free", "damped", "velocity_lock"}:
            raise ValueError("invalid gravity mode")
        ids = tuple(int(value) for value in motor_ids)
        if not ids or len(set(ids)) != len(ids) or any(value < 1 or value > 6 for value in ids):
            raise ValueError("gravity IDs must be a unique non-empty subset of J1..J6")
        return self.request(f"DEMO START GRAVITY {mode} {','.join(map(str, ids))} {int(csv)}")

    def stop_gravity(self) -> dict[str, Any]:
        return self.request("DEMO STOP disable")

    def hold(self, velocity_limit: float, *, mode: str = "pos_vel") -> dict[str, Any]:
        value = float(velocity_limit)
        if not math.isfinite(value) or value <= 0:
            raise ValueError("hold velocity limit must be finite and positive")
        if mode not in {"pos_vel", "mit"}:
            raise ValueError("hold mode must be pos_vel or mit")
        return self.request(f"HOLD {value:.12g} {mode}")

    def move_arm_posvel(self, positions, velocity_limits):
        if len(positions) != 6 or len(velocity_limits) != 6:
            raise ValueError("arm arrays must contain six values")
        values = [*map(float, positions), *map(float, velocity_limits)]
        if not all(math.isfinite(value) for value in values):
            raise ValueError("arm position and velocity values must be finite")
        if any(value <= 0 for value in values[6:]):
            raise ValueError("arm velocity limits must be positive")
        return self.request("MOVE_ARM_POSVEL " + " ".join(f"{value:.17g}" for value in values))

    def move_posvel(self, motor_id, position, velocity_limit):
        motor = int(motor_id)
        target = float(position)
        velocity = float(velocity_limit)
        if motor < 1 or motor > 7:
            raise ValueError("motor_id must be in J1..J7")
        if not math.isfinite(target) or not math.isfinite(velocity) or velocity <= 0:
            raise ValueError("position must be finite and velocity limit must be finite and positive")
        return self.request(
            f"MOVE {motor} pos_vel {target:.17g} 0 {velocity:.17g} 0 0 0"
        )

    def move_arm_mit(self, positions, kp, kd) -> dict[str, Any]:
        from .common import validate_vector

        q = validate_vector("MIT arm positions", positions, size=6)
        gains_p = validate_vector("MIT arm kp", kp, size=6)
        gains_d = validate_vector("MIT arm kd", kd, size=6)
        if any(value < 0 for value in (*gains_p, *gains_d)):
            raise ValueError("MIT gains must be non-negative")
        return self.request(
            "MOVE_ARM_MIT "
            + " ".join(f"{value:.17g}" for value in (*q, *gains_p, *gains_d))
        )

    def move_mit(self, motor_id, position, kp, kd, *, velocity=0.0, torque=0.0):
        motor = int(motor_id)
        values = tuple(map(float, (position, velocity, kp, kd, torque)))
        if motor < 1 or motor > 7:
            raise ValueError("motor_id must be in J1..J7")
        if not all(math.isfinite(value) for value in values):
            raise ValueError("MIT command values must be finite")
        if kp < 0 or kd < 0:
            raise ValueError("MIT gains must be non-negative")
        return self.request(
            f"MOVE {motor} mit {position:.17g} {velocity:.17g} 0 "
            f"{kp:.17g} {kd:.17g} {torque:.17g}"
        )

    def follow_mit(self, positions, velocities, kp, kd) -> dict[str, Any]:
        from .common import validate_vector

        q = validate_vector("MIT follower positions", positions)
        dq = validate_vector("MIT follower velocities", velocities)
        gains_p = validate_vector("MIT follower kp", kp)
        gains_d = validate_vector("MIT follower kd", kd)
        if any(value < 0 for value in (*gains_p, *gains_d)):
            raise ValueError("MIT gains must be non-negative")
        values = (*q, *dq, *gains_p, *gains_d)
        return self.request(
            "FOLLOW_MIT " + " ".join(f"{value:.17g}" for value in values)
        )

    def exit_disable(self) -> dict[str, Any]:
        return self.request("EXIT disable")
