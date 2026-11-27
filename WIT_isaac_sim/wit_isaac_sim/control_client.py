"""UDP joint tests, kinematic moves and time-parameterized trajectories."""

from __future__ import annotations

import socket
import time
import uuid

import numpy as np

from .protocol import JointCommand, StateRequest, StateResponse, decode_packet, encode_packet
from .registry import ProductSpec


def minimum_jerk_samples(
    start: np.ndarray, goal: np.ndarray, duration: float, rate_hz: float
) -> list[tuple[float, np.ndarray]]:
    if duration <= 0 or rate_hz <= 0:
        raise ValueError("duration and rate_hz must be positive")
    count = max(2, int(round(duration * rate_hz)) + 1)
    result = []
    for elapsed in np.linspace(0.0, duration, count):
        u = elapsed / duration
        blend = 10.0 * u**3 - 15.0 * u**4 + 6.0 * u**5
        result.append((float(elapsed), start + blend * (goal - start)))
    return result


def velocity_limited_duration(
    start: np.ndarray, goal: np.ndarray, maximum_velocity: np.ndarray, minimum: float = 0.5
) -> float:
    # Peak derivative of the minimum-jerk blend is 1.875 / duration.
    required = 1.875 * np.abs(goal - start) / maximum_velocity
    return max(float(minimum), float(np.max(required)))


class IsaacUdpClient:
    def __init__(self, spec: ProductSpec, timeout: float = 1.0) -> None:
        self.spec = spec
        self.sequence = 0
        self.source = f"wit_isaac_control:{uuid.uuid4().hex}"
        self.command_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.feedback_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.feedback_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.feedback_socket.bind((spec.host, spec.feedback_port))
        self.feedback_socket.settimeout(timeout)

    def close(self) -> None:
        self.command_socket.close()
        self.feedback_socket.close()

    def send(self, positions: np.ndarray, gripper: float | None = None) -> None:
        packet = JointCommand(
            sequence=self.sequence,
            joint_positions=tuple(float(value) for value in positions),
            gripper_position=gripper,
            source=self.source,
        )
        self.sequence += 1
        self.command_socket.sendto(
            encode_packet(packet), (self.spec.host, self.spec.command_port)
        )

    def state(self) -> StateResponse:
        request_id = uuid.uuid4().hex
        self.command_socket.sendto(
            encode_packet(StateRequest(request_id)), (self.spec.host, self.spec.command_port)
        )
        deadline = time.monotonic() + self.feedback_socket.gettimeout()
        while time.monotonic() < deadline:
            packet = decode_packet(self.feedback_socket.recvfrom(65535)[0])
            if isinstance(packet, StateResponse) and packet.request_id == request_id:
                return packet
        raise TimeoutError("Isaac Sim state response timed out")

    def execute(
        self,
        goal: np.ndarray,
        *,
        duration: float | None = None,
        rate_hz: float = 100.0,
        gripper: float | None = None,
    ) -> StateResponse:
        state = self.state()
        start = np.asarray(state.joint_positions)
        goal = np.asarray(goal, dtype=float)
        if duration is None:
            duration = velocity_limited_duration(start, goal, np.asarray(self.spec.max_velocity))
        wall_start = time.monotonic()
        for elapsed, positions in minimum_jerk_samples(start, goal, duration, rate_hz):
            delay = wall_start + elapsed - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            self.send(positions, gripper=gripper)
        settle_deadline = time.monotonic() + 2.0
        final = self.state()
        while time.monotonic() < settle_deadline:
            velocities = (
                np.zeros(6)
                if final.joint_velocities is None
                else np.asarray(final.joint_velocities)
            )
            if (
                float(np.max(np.abs(np.asarray(final.joint_positions) - goal))) <= 0.01
                and float(np.max(np.abs(velocities))) <= 0.05
            ):
                break
            time.sleep(0.02)
            final = self.state()
        return final
