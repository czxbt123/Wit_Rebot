"""动作例程共用的 MuJoCo 步进和查看器运行器。"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
import math
import time

import mujoco
import numpy as np

from .joint_controller import JointPositionController
from ..registry import ModelSpec, ProductSpec, load_model


UpdateCallback = Callable[[float, "SimulationRunner"], None]
StepCallback = Callable[[float, "SimulationRunner"], None]


@dataclass(frozen=True)
class ActionResult:
    product_id: str
    model_name: str
    elapsed_simulation: float
    final_positions: np.ndarray
    max_tracking_error: float


class SimulationRunner:
    """加载任一产品，并以相同方式执行有限时长动作。"""

    def __init__(
        self,
        product_id: str,
        model_name: str | None = None,
        *,
        controlled: bool = True,
        kp: float = 40.0,
        kd: float = 8.0,
    ) -> None:
        self.product: ProductSpec
        self.model_spec: ModelSpec
        self.product, self.model_spec, self.model = load_model(product_id, model_name)
        self.data = mujoco.MjData(self.model)
        self._gripper_joint_ids = tuple(
            mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            for name in ("L_finger_joint", "R_finger_joint")
        )
        self._gripper_actuator_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, "gripper_position"
        )
        # ROS/MoveIt exposes jaw opening (0 closed, 0.04 m open), whereas the
        # MJCF slide coordinates measure closure.  Panthera starts closed; the
        # pick action explicitly opens it before approaching an object.
        self._gripper_target_opening = 0.0
        if self.has_gripper:
            for joint_id in self._gripper_joint_ids:
                self.data.qpos[int(self.model.jnt_qposadr[joint_id])] = 0.04
            self.data.ctrl[self._gripper_actuator_id] = 0.04
            mujoco.mj_forward(self.model, self.data)
        self.controller = (
            JointPositionController(self.product, self.model, self.data, kp=kp, kd=kd)
            if controlled
            else None
        )

    @property
    def has_gripper(self) -> bool:
        return self._gripper_actuator_id >= 0 and all(
            joint_id >= 0 for joint_id in self._gripper_joint_ids
        )

    def set_gripper_opening(self, opening: float) -> None:
        """Set the ROS/MoveIt finger coordinate: 0 m closed, 0.04 m open."""
        if not self.has_gripper:
            raise RuntimeError("当前 MuJoCo 模型没有动态夹爪")
        if opening < -1e-9 or opening > 0.04 + 1e-9:
            raise ValueError("夹爪开度必须位于 [0, 0.04] m")
        self._gripper_target_opening = float(np.clip(opening, 0.0, 0.04))

    def gripper_state(self) -> tuple[list[float], list[float], list[float]]:
        if not self.has_gripper:
            return [], [], []
        left_id, _right_id = self._gripper_joint_ids
        left_qpos = int(self.model.jnt_qposadr[left_id])
        left_dof = int(self.model.jnt_dofadr[left_id])
        opening = 0.04 - float(self.data.qpos[left_qpos])
        opening_velocity = -float(self.data.qvel[left_dof])
        actuator_force = float(self.data.qfrc_actuator[left_dof])
        return (
            [opening, -opening],
            [opening_velocity, -opening_velocity],
            [actuator_force, -actuator_force],
        )

    def apply_gripper(self) -> None:
        if self.has_gripper:
            # The MJCF slide coordinate is closure; ROS exposes opening.
            self.data.ctrl[self._gripper_actuator_id] = 0.04 - self._gripper_target_opening

    def arm_positions(self) -> np.ndarray:
        if self.controller is not None:
            return self.controller.current_positions(self.data)
        positions = []
        for name in self.product.required_joints:
            joint_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            positions.append(self.data.qpos[self.model.jnt_qposadr[joint_id]])
        return np.asarray(positions)

    def _step(
        self,
        start_time: float,
        update: UpdateCallback | None,
        after_step: StepCallback | None,
    ) -> float:
        elapsed = self.data.time - start_time
        if update is not None:
            update(elapsed, self)
        if self.controller is not None:
            self.controller.apply(self.data)
        self.apply_gripper()
        mujoco.mj_step(self.model, self.data)
        if after_step is not None:
            after_step(self.data.time - start_time, self)
        if self.controller is None:
            return 0.0
        return float(np.max(np.abs(self.controller.tracking_error(self.data))))

    def run(
        self,
        duration: float,
        *,
        update: UpdateCallback | None = None,
        after_step: StepCallback | None = None,
        viewer: bool = True,
        viewer_fps: float = 60.0,
        show_collision: bool = False,
    ) -> ActionResult:
        if duration <= 0:
            raise ValueError("动作持续时间必须大于0")
        if viewer_fps <= 0:
            raise ValueError("查看器帧率必须大于0")

        start_time = self.data.time
        end_time = start_time + duration
        max_error = 0.0

        if viewer:
            from mujoco import viewer as mujoco_viewer

            frame_period = 1.0 / viewer_fps
            next_frame_time = start_time
            wall_start = time.perf_counter()
            with mujoco_viewer.launch_passive(self.model, self.data) as window:
                window.opt.geomgroup[3] = int(show_collision)
                while window.is_running() and self.data.time < end_time:
                    next_frame_time = min(end_time, next_frame_time + frame_period)
                    while self.data.time < next_frame_time:
                        max_error = max(max_error, self._step(start_time, update, after_step))
                    target_wall = wall_start + (self.data.time - start_time)
                    remaining = target_wall - time.perf_counter()
                    if remaining > 0:
                        time.sleep(remaining)
                    window.sync()
            shutdown_deadline = time.perf_counter() + 5.0
            while window.m is not None and time.perf_counter() < shutdown_deadline:
                time.sleep(0.01)
        else:
            steps = math.ceil(duration / self.model.opt.timestep)
            for _ in range(steps):
                max_error = max(max_error, self._step(start_time, update, after_step))

        return ActionResult(
            product_id=self.product.product_id,
            model_name=self.model_spec.name,
            elapsed_simulation=self.data.time - start_time,
            final_positions=self.arm_positions(),
            max_tracking_error=max_error,
        )
