"""WIT hardware-to-Pinocchio-model joint mappings."""

from .wit_joint_map import (
    gripper_motor_to_model_positions,
    model_gripper_to_motor_angle,
    motor_positions_to_model_q,
)

__all__ = [
    "gripper_motor_to_model_positions",
    "model_gripper_to_motor_angle",
    "motor_positions_to_model_q",
]
