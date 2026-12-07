"""Drive-side motor behavior shared by the Gazebo bridge and unit tests."""

from __future__ import annotations

import threading
from typing import Any

import numpy as np


class MotorModel:
    ARM_COUNT = 6
    MOTOR_COUNT = 7

    def __init__(self) -> None:
        self.lock = threading.RLock()
        self.commands: dict[int, dict[str, Any]] = {}
        self.enabled = np.zeros(self.MOTOR_COUNT, dtype=bool)
        self.position_reference = np.zeros(self.MOTOR_COUNT, dtype=float)
        self.posvel_kp = np.asarray([500.0, 1 / 0.0098, 1 / 0.0116, 1 / 0.0045, 400.0, 300.0])
        self.posvel_kd = np.asarray([18.0, 7.0, 7.0, 10.0, 12.0, 10.0])
        self.velocity_kp = np.asarray([4.0, 6.0, 6.0, 3.5, 2.5, 2.0])
        # Gazebo starts integrating gravity before the ROS 2 hardware frontend
        # owns the runtime. Hold the spawn pose only until the first enabled
        # arm command arrives; afterwards witd is the sole command owner.
        self.startup_hold_active = True
        self.startup_hold_position = np.zeros(self.ARM_COUNT, dtype=float)
        # ROS topic transport adds more phase delay than an in-drive loop, so
        # this temporary brake is intentionally soft and strongly damped.
        self.startup_hold_kp = np.asarray([10.0, 20.0, 20.0, 8.0, 4.0, 4.0])
        self.startup_hold_kd = np.asarray([5.0, 8.0, 8.0, 4.0, 2.0, 2.0])
        self.startup_hold_limit = np.asarray([5.0, 10.0, 10.0, 5.0, 3.0, 3.0])

    def set_startup_hold(self, measured: np.ndarray) -> None:
        """Latch the first complete Gazebo pose before publishing efforts."""
        with self.lock:
            if self.startup_hold_active:
                self.startup_hold_position[:] = measured[: self.ARM_COUNT]
                self.position_reference[: self.ARM_COUNT] = measured[: self.ARM_COUNT]

    def update(self, commands: list[dict[str, Any]], measured: np.ndarray) -> None:
        if not commands:
            raise ValueError("motor_exchange requires a non-empty commands array")
        seen: set[int] = set()
        with self.lock:
            for raw in commands:
                motor_id = int(raw["id"])
                if motor_id < 1 or motor_id > self.MOTOR_COUNT or motor_id in seen:
                    raise ValueError(f"invalid or duplicate Gazebo motor id {motor_id}")
                seen.add(motor_id)
                mode = str(raw.get("mode", "disabled"))
                if mode not in {"disabled", "mit", "position_velocity", "velocity"}:
                    raise ValueError(f"unsupported Gazebo motor mode {mode!r}")
                command = {
                    "id": motor_id,
                    "enabled": bool(raw.get("enabled", False)),
                    "mode": mode,
                    "position": float(raw.get("position", 0.0)),
                    "velocity": float(raw.get("velocity", 0.0)),
                    "kp": float(raw.get("kp", 0.0)),
                    "kd": float(raw.get("kd", 0.0)),
                    "torque_ff": float(raw.get("torque_ff", 0.0)),
                    "torque_limit": abs(float(raw.get("torque_limit", np.inf))),
                }
                numeric = [command[key] for key in ("position", "velocity", "kp", "kd", "torque_ff", "torque_limit")]
                if not np.all(np.isfinite(numeric)) or command["kp"] < 0 or command["kd"] < 0:
                    raise ValueError(f"motor J{motor_id} command contains invalid values")
                if command["torque_limit"] <= 0:
                    raise ValueError(f"motor J{motor_id} torque limit must be positive")
                previous = self.commands.get(motor_id)
                self.commands[motor_id] = command
                self.enabled[motor_id - 1] = command["enabled"]
                if motor_id <= self.ARM_COUNT and command["enabled"] and mode != "disabled":
                    self.startup_hold_active = False
                if (
                    motor_id <= self.ARM_COUNT
                    and command["enabled"]
                    and mode == "position_velocity"
                    and (previous is None or previous.get("mode") != mode)
                ):
                    self.position_reference[motor_id - 1] = measured[motor_id - 1]

    def step(self, q: np.ndarray, dq: np.ndarray, dt: float) -> tuple[np.ndarray, float | None]:
        efforts = np.zeros(self.ARM_COUNT, dtype=float)
        gripper_target = None
        with self.lock:
            if self.startup_hold_active:
                efforts[:] = self.startup_hold_kp * (self.startup_hold_position - q)
                efforts[:] -= self.startup_hold_kd * dq
                efforts[:] = np.clip(
                    efforts, -self.startup_hold_limit, self.startup_hold_limit
                )
            for index in range(self.ARM_COUNT):
                command = self.commands.get(index + 1)
                if command is None or not self.enabled[index] or command["mode"] == "disabled":
                    continue
                if command["mode"] == "mit":
                    torque = command["kp"] * (command["position"] - q[index])
                    torque += command["kd"] * (command["velocity"] - dq[index])
                    torque += command["torque_ff"]
                elif command["mode"] == "position_velocity":
                    maximum_speed = abs(command["velocity"])
                    delta = command["position"] - self.position_reference[index]
                    self.position_reference[index] += float(np.clip(delta, -maximum_speed * dt, maximum_speed * dt))
                    torque = self.posvel_kp[index] * (self.position_reference[index] - q[index])
                    torque -= self.posvel_kd[index] * dq[index]
                else:
                    torque = self.velocity_kp[index] * (command["velocity"] - dq[index])
                efforts[index] = np.clip(torque, -command["torque_limit"], command["torque_limit"])
            command = self.commands.get(7)
            if command is not None and self.enabled[6] and command["mode"] != "disabled":
                gripper_target = 0.02 * float(np.clip(command["position"], 0.0, 2.0))
        return efforts, gripper_target

    def position_step(self, q: np.ndarray, dt: float) -> tuple[np.ndarray, float | None]:
        """Map drive commands onto Gazebo's stable position servo.

        The official Panthera Gazebo stack also uses position command
        interfaces. witd remains the only command owner; this method is the
        simulator-side equivalent of the motor drive's innermost servo.
        """
        targets = q.copy()
        gripper_target = None
        with self.lock:
            if self.startup_hold_active:
                targets[:] = self.startup_hold_position
            for index in range(self.ARM_COUNT):
                command = self.commands.get(index + 1)
                if command is None or not self.enabled[index] or command["mode"] == "disabled":
                    continue
                if command["mode"] == "position_velocity":
                    maximum_speed = abs(command["velocity"])
                    delta = command["position"] - self.position_reference[index]
                    self.position_reference[index] += float(
                        np.clip(delta, -maximum_speed * dt, maximum_speed * dt)
                    )
                    targets[index] = self.position_reference[index]
                elif command["mode"] == "velocity":
                    self.position_reference[index] = q[index] + command["velocity"] * dt
                    targets[index] = self.position_reference[index]
                else:
                    targets[index] = command["position"]
            command = self.commands.get(7)
            if command is not None and self.enabled[6] and command["mode"] != "disabled":
                gripper_target = 0.02 * float(np.clip(command["position"], 0.0, 2.0))
        return targets, gripper_target

    def statuses(self) -> list[int]:
        with self.lock:
            return [int(value) for value in self.enabled]
