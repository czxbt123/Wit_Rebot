"""Read-only robot pose acquisition through the existing witd service."""

from __future__ import annotations

from dataclasses import dataclass
import json
import socket

import numpy as np


@dataclass(frozen=True)
class RobotPose:
    base_from_gripper: np.ndarray
    joints_rad: np.ndarray
    velocities_rad_s: np.ndarray
    runtime_state: str

    @property
    def maximum_speed_rad_s(self) -> float:
        return float(np.max(np.abs(self.velocities_rad_s)))


class WitdSnapshotClient:
    """Minimal WIT_RPC/1 client that only sends HELLO and SNAPSHOT."""

    def __init__(self, endpoint: str = "127.0.0.1:8765", timeout_s: float = 1.0):
        host, separator, port = endpoint.rpartition(":")
        if not separator or host not in {"127.0.0.1", "localhost"}:
            raise ValueError("witd endpoint must be localhost:port")
        self.host = host
        self.port = int(port)
        self.timeout_s = float(timeout_s)

    def request(self, command: str) -> dict:
        if command not in {"HELLO", "SNAPSHOT"}:
            raise ValueError("calibration client permits only HELLO and SNAPSHOT")
        with socket.create_connection(
            (self.host, self.port), timeout=self.timeout_s
        ) as connection:
            connection.settimeout(self.timeout_s)
            connection.sendall((command + "\n").encode("utf-8"))
            chunks = bytearray()
            while b"\n" not in chunks:
                data = connection.recv(4096)
                if not data:
                    raise ConnectionError("witd closed the RPC connection")
                chunks.extend(data)
                if len(chunks) > 65536:
                    raise ValueError("witd response exceeds 64 KiB")
        line = bytes(chunks).split(b"\n", 1)[0]
        response = json.loads(line.decode("utf-8"))
        if not response.get("ok", False):
            raise RuntimeError(response.get("error", "witd RPC request failed"))
        return response


class WitdRobotPoseSource:
    """Convert live J1--J6 feedback into T_base_gripper with WIT Pinocchio."""

    def __init__(self, endpoint: str = "127.0.0.1:8765") -> None:
        try:
            from wit_pinocchio.kinematics import (
                compute_fk,
                get_arm_joint_count,
                load_robot_model,
                pad_q_for_model,
            )
        except ImportError as error:
            raise RuntimeError(
                "WIT Pinocchio is unavailable in the camera environment"
            ) from error
        self._compute_fk = compute_fk
        self._pad_q_for_model = pad_q_for_model
        self.model = load_robot_model()
        self.arm_joint_count = get_arm_joint_count(self.model)
        if self.arm_joint_count != 6:
            raise ValueError("Eye-in-Hand collector requires a six-axis arm")
        self.client = WitdSnapshotClient(endpoint)
        hello = self.client.request("HELLO")
        if hello.get("protocol") != "WIT_RPC/1":
            raise RuntimeError("unexpected witd RPC protocol")

    def read(self) -> RobotPose:
        snapshot = self.client.request("SNAPSHOT")
        motors = snapshot.get("motors", [])
        by_joint = {
            item.get("joint_name"): item
            for item in motors
            if isinstance(item, dict)
        }
        joints = []
        velocities = []
        for index in range(1, 7):
            name = f"joint{index}"
            motor = by_joint.get(name)
            if not motor or not motor.get("online", False):
                raise RuntimeError(f"witd has no live feedback for {name}")
            if "position" not in motor or "velocity" not in motor:
                raise RuntimeError(f"witd snapshot is incomplete for {name}")
            joints.append(float(motor["position"]))
            velocities.append(float(motor["velocity"]))
        joint_array = np.asarray(joints, dtype=np.float64)
        model_q = self._pad_q_for_model(
            self.model, joint_array, controlled_joints=self.arm_joint_count
        )
        _, _, transform = self._compute_fk(self.model, model_q)
        return RobotPose(
            base_from_gripper=np.asarray(transform, dtype=np.float64),
            joints_rad=joint_array,
            velocities_rad_s=np.asarray(velocities, dtype=np.float64),
            runtime_state=str(snapshot.get("state", "unknown")),
        )


def stationary_pair(
    first: RobotPose,
    second: RobotPose,
    maximum_speed_rad_s: float = 0.02,
    maximum_joint_delta_rad: float = 0.003,
) -> None:
    speed = max(first.maximum_speed_rad_s, second.maximum_speed_rad_s)
    delta = float(np.max(np.abs(second.joints_rad - first.joints_rad)))
    if speed > maximum_speed_rad_s:
        raise RuntimeError(
            f"robot is moving: maximum measured speed {speed:.4f} rad/s"
        )
    if delta > maximum_joint_delta_rad:
        raise RuntimeError(
            f"robot changed pose during capture: maximum joint delta {delta:.5f} rad"
        )
