"""与产品模型解耦的仿真姿态保持控制。"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import mujoco
import numpy as np

from .registry import ProductSpec


@dataclass(frozen=True)
class ControlledJoint:
    joint_id: int
    qpos_id: int
    dof_id: int
    actuator_id: int | None


class PoseHoldController:
    """对登记的机械臂关节执行重力补偿和 PD 初始姿态保持。

    有关节力矩执行器时写入 ``ctrl``；旧模型没有执行器时，使用
    ``qfrc_applied`` 作为仿真兼容后备。自由物体和未登记关节不受控制。
    """

    def __init__(
        self,
        product: ProductSpec,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        *,
        kp: float = 40.0,
        kd: float = 8.0,
    ) -> None:
        if kp < 0 or kd < 0:
            raise ValueError("姿态保持增益不能为负数")
        self.model = model
        self.kp = kp
        self.kd = kd

        actuator_by_joint = {
            int(model.actuator_trnid[actuator_id, 0]): actuator_id
            for actuator_id in range(model.nu)
            if int(model.actuator_trnid[actuator_id, 0]) >= 0
        }
        joints: list[ControlledJoint] = []
        for name in product.required_joints:
            joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
            if joint_id < 0:
                raise ValueError(f"姿态保持找不到关节 {name}")
            if int(model.jnt_type[joint_id]) != int(mujoco.mjtJoint.mjJNT_HINGE):
                raise ValueError(f"姿态保持目前只支持单自由度转动关节：{name}")
            joints.append(
                ControlledJoint(
                    joint_id=joint_id,
                    qpos_id=int(model.jnt_qposadr[joint_id]),
                    dof_id=int(model.jnt_dofadr[joint_id]),
                    actuator_id=actuator_by_joint.get(joint_id),
                )
            )
        self.joints = tuple(joints)
        self.target_qpos = np.array([data.qpos[joint.qpos_id] for joint in joints])
        mujoco.mj_forward(model, data)

    def apply(self, data: mujoco.MjData) -> None:
        """在每次 ``mj_step`` 前更新保持力矩。"""
        if self.model.nu:
            data.ctrl[:] = 0
        data.qfrc_applied[:] = 0

        for target, joint in zip(self.target_qpos, self.joints):
            error = target - data.qpos[joint.qpos_id]
            torque = (
                data.qfrc_bias[joint.dof_id]
                + self.kp * error
                - self.kd * data.qvel[joint.dof_id]
            )
            if joint.actuator_id is None:
                data.qfrc_applied[joint.dof_id] = torque
                continue

            actuator_id = joint.actuator_id
            gear = self.model.actuator_gear[actuator_id, 0]
            if abs(gear) < 1e-12:
                raise ValueError(f"执行器 {actuator_id} 的 gear 不能为0")
            control = torque / gear
            if self.model.actuator_ctrllimited[actuator_id]:
                low, high = self.model.actuator_ctrlrange[actuator_id]
                control = np.clip(control, low, high)
            data.ctrl[actuator_id] = control


class MotorCommandController:
    """Low-level motor behavior used when the same ``witd`` drives MuJoCo.

    Unlike :class:`PoseHoldController`, this class never adds ``qfrc_bias``.
    Gravity feed-forward comes from the real WIT control stack, exactly as it
    does on hardware, so simulation cannot accidentally compensate gravity
    twice.
    """

    def __init__(self, pose_controller: PoseHoldController, *, has_gripper: bool) -> None:
        self.model = pose_controller.model
        self.joints = pose_controller.joints
        self.has_gripper = has_gripper
        self.motor_count = len(self.joints) + int(has_gripper)
        self._commands: dict[int, dict[str, Any]] = {}
        self._enabled = np.zeros(self.motor_count, dtype=bool)
        self._position_reference = np.array(
            [0.0] * len(self.joints) + ([0.0] if has_gripper else []), dtype=float
        )
        self._gripper_qpos_id: int | None = None
        if has_gripper:
            finger_joint = mujoco.mj_name2id(
                self.model, mujoco.mjtObj.mjOBJ_JOINT, "L_finger_joint"
            )
            if finger_joint >= 0:
                self._gripper_qpos_id = int(self.model.jnt_qposadr[finger_joint])
        # Deliberately model a drive-side POS_VEL loop, rather than reusing
        # the host MIT gains.  These are motor-model defaults and can later be
        # promoted into the product registry when identified from hardware.
        self._posvel_kp = np.asarray(
            # J2/J3/J4 are the inverse of the measured drive compliance in
            # configs/controllers/Wit_Rebot_HT/posvel.yaml.  The existing
            # Pinocchio position feed-forward can therefore cancel simulated
            # gravity exactly as it does on the real drive.
            [500.0, 1.0 / 0.0098, 1.0 / 0.0116, 1.0 / 0.0045, 400.0, 300.0][
                : len(self.joints)
            ],
            dtype=float,
        )
        self._posvel_kd = np.asarray(
            [18.0, 7.0, 7.0, 10.0, 12.0, 10.0][: len(self.joints)],
            dtype=float,
        )
        self._velocity_kp = np.asarray(
            [4.0, 6.0, 6.0, 3.5, 2.5, 2.0][: len(self.joints)],
            dtype=float,
        )

    def update_commands(self, commands: list[dict[str, Any]], data: mujoco.MjData) -> None:
        seen: set[int] = set()
        for raw in commands:
            motor_id = int(raw["id"])
            if motor_id < 1 or motor_id > self.motor_count or motor_id in seen:
                raise ValueError(f"invalid or duplicate MuJoCo motor id {motor_id}")
            seen.add(motor_id)
            mode = str(raw.get("mode", "disabled"))
            if mode not in {"disabled", "mit", "position_velocity", "velocity"}:
                raise ValueError(f"unsupported MuJoCo motor mode {mode!r}")
            previous = self._commands.get(motor_id)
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
            numeric = [
                command[key]
                for key in ("position", "velocity", "kp", "kd", "torque_ff")
            ]
            if not np.all(np.isfinite(numeric)) or command["kp"] < 0 or command["kd"] < 0:
                raise ValueError(f"motor J{motor_id} command contains invalid values")
            if not np.isfinite(command["torque_limit"]) or command["torque_limit"] <= 0:
                raise ValueError(f"motor J{motor_id} torque limit must be positive")
            self._commands[motor_id] = command
            self._enabled[motor_id - 1] = command["enabled"]
            if command["enabled"] and mode == "position_velocity" and motor_id <= len(self.joints):
                # On the first POS_VEL packet, start the simulated internal
                # setpoint at measured position to avoid a synthetic jump.
                if previous is None or previous.get("mode") != "position_velocity":
                    joint = self.joints[motor_id - 1]
                    self._position_reference[motor_id - 1] = data.qpos[joint.qpos_id]
            if (
                command["enabled"]
                and mode == "position_velocity"
                and motor_id == self.motor_count
                and self.has_gripper
                and (previous is None or not previous["enabled"] or previous["mode"] != mode)
            ):
                # MJCF stores finger closure; Panthera J7 stores opening with
                # 2 rad == 40 mm.  Start the simulated drive's internal
                # position reference at measured feedback, just like J1-J6.
                assert self._gripper_qpos_id is not None
                opening_m = 0.04 - float(data.qpos[self._gripper_qpos_id])
                # A soft joint stop can settle just outside the nominal limits.
                # Bound only the drive reference, leaving raw qpos and feedback intact.
                self._position_reference[-1] = np.clip(opening_m / 0.02, 0.0, 2.0)

    def apply(self, data: mujoco.MjData, *, set_gripper_position) -> None:
        if self.model.nu:
            data.ctrl[:] = 0
        data.qfrc_applied[:] = 0
        dt = float(self.model.opt.timestep)

        for index, joint in enumerate(self.joints):
            motor_id = index + 1
            command = self._commands.get(motor_id)
            if command is None or not self._enabled[index] or command["mode"] == "disabled":
                continue
            q = float(data.qpos[joint.qpos_id])
            dq = float(data.qvel[joint.dof_id])
            mode = command["mode"]
            if mode == "mit":
                torque = (
                    command["kp"] * (command["position"] - q)
                    + command["kd"] * (command["velocity"] - dq)
                    + command["torque_ff"]
                )
            elif mode == "position_velocity":
                maximum_speed = abs(command["velocity"])
                delta = command["position"] - self._position_reference[index]
                self._position_reference[index] += float(
                    np.clip(delta, -maximum_speed * dt, maximum_speed * dt)
                )
                torque = (
                    self._posvel_kp[index] * (self._position_reference[index] - q)
                    - self._posvel_kd[index] * dq
                )
            elif mode == "velocity":
                torque = self._velocity_kp[index] * (command["velocity"] - dq)
            else:
                continue
            torque = float(np.clip(torque, -command["torque_limit"], command["torque_limit"]))
            if joint.actuator_id is None:
                data.qfrc_applied[joint.dof_id] = torque
            else:
                actuator_id = joint.actuator_id
                gear = float(self.model.actuator_gear[actuator_id, 0])
                control = torque / gear
                if self.model.actuator_ctrllimited[actuator_id]:
                    low, high = self.model.actuator_ctrlrange[actuator_id]
                    control = float(np.clip(control, low, high))
                data.ctrl[actuator_id] = control

        if not self.has_gripper:
            return
        gripper_id = len(self.joints) + 1
        gripper = self._commands.get(gripper_id)
        if gripper is None or not self._enabled[-1] or gripper["mode"] == "disabled":
            return
        # Panthera J7 is 0 rad closed and 2 rad open.  POS_VEL targets are
        # intentionally slew limited inside the simulated drive: witd sends
        # the final goal plus a velocity, as it does to the real motor, rather
        # than streaming an already interpolated J7 position.
        requested_rad = float(np.clip(gripper["position"], 0.0, 2.0))
        if gripper["mode"] == "position_velocity":
            maximum_speed = abs(float(gripper["velocity"]))
            delta = requested_rad - self._position_reference[-1]
            self._position_reference[-1] += float(
                np.clip(delta, -maximum_speed * dt, maximum_speed * dt)
            )
            target_rad = float(self._position_reference[-1])
        else:
            target_rad = requested_rad
        set_gripper_position(0.02 * target_rad)
