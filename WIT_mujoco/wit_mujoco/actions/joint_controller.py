"""可修改目标的通用六关节位置控制器。"""

from __future__ import annotations

from collections.abc import Mapping, Sequence

import mujoco
import numpy as np

from ..control import PoseHoldController
from ..registry import ProductSpec


class JointPositionController(PoseHoldController):
    """在重力补偿基础上跟踪关节位置目标。"""

    def __init__(
        self,
        product: ProductSpec,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        *,
        kp: float = 40.0,
        kd: float = 8.0,
    ) -> None:
        super().__init__(product, model, data, kp=kp, kd=kd)
        self.joint_names = tuple(product.required_joints)
        self._index = {name: index for index, name in enumerate(self.joint_names)}

    def current_positions(self, data: mujoco.MjData) -> np.ndarray:
        return np.array([data.qpos[joint.qpos_id] for joint in self.joints])

    def set_target(self, values: Mapping[str, float] | Sequence[float]) -> None:
        """设置目标；超出MJCF关节范围时立即报错。"""
        target = self.target_qpos.copy()
        if isinstance(values, Mapping):
            unknown = set(values) - set(self._index)
            if unknown:
                raise KeyError(f"未知关节：{', '.join(sorted(unknown))}")
            for name, value in values.items():
                target[self._index[name]] = float(value)
        else:
            target = np.asarray(values, dtype=float)
            if target.shape != (len(self.joints),):
                raise ValueError(f"目标必须包含 {len(self.joints)} 个关节值")

        limit_tolerance = 1e-6
        for index, (value, name, joint) in enumerate(
            zip(target, self.joint_names, self.joints)
        ):
            if self.model.jnt_limited[joint.joint_id]:
                low, high = self.model.jnt_range[joint.joint_id]
                if value < low - limit_tolerance or value > high + limit_tolerance:
                    raise ValueError(f"{name} 目标 {value:.4f} 超出范围 [{low:.4f}, {high:.4f}]")
                # Spline interpolation can produce machine-epsilon overshoot
                # at an exact URDF/MJCF limit. Accept only that narrow band.
                target[index] = np.clip(value, low, high)
        self.target_qpos = target.copy()

    def tracking_error(self, data: mujoco.MjData) -> np.ndarray:
        return self.target_qpos - self.current_positions(data)
