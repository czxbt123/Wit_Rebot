"""与产品模型解耦的仿真姿态保持控制。"""

from __future__ import annotations

from dataclasses import dataclass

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
