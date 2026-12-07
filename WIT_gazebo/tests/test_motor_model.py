import importlib.util
from pathlib import Path

import numpy as np


MODULE = Path(__file__).parents[1] / "ros2_ws/src/wit_gazebo/wit_gazebo/motor_model.py"
spec = importlib.util.spec_from_file_location("wit_gazebo_motor_model", MODULE)
module = importlib.util.module_from_spec(spec)
assert spec.loader is not None
spec.loader.exec_module(module)
MotorModel = module.MotorModel


def command(motor_id, mode="mit", **values):
    return {
        "id": motor_id,
        "enabled": True,
        "mode": mode,
        "position": values.get("position", 0.0),
        "velocity": values.get("velocity", 0.0),
        "kp": values.get("kp", 0.0),
        "kd": values.get("kd", 0.0),
        "torque_ff": values.get("torque_ff", 0.0),
        "torque_limit": values.get("torque_limit", 10.0),
    }


def test_mit_and_torque_limit():
    model = MotorModel()
    model.update([command(1, position=1.0, kp=20.0, torque_limit=3.0)], np.zeros(7))
    efforts, gripper = model.step(np.zeros(6), np.zeros(6), 0.005)
    assert efforts[0] == 3.0
    assert gripper is None


def test_posvel_reference_is_rate_limited():
    model = MotorModel()
    model.update([command(2, "position_velocity", position=1.0, velocity=0.5)], np.zeros(7))
    efforts, _ = model.step(np.zeros(6), np.zeros(6), 0.01)
    assert 0.0 < model.position_reference[1] <= 0.0050001
    assert efforts[1] > 0.0


def test_j7_maps_two_radians_to_40_mm():
    model = MotorModel()
    model.update([command(7, position=2.0)], np.zeros(7))
    _, gripper = model.step(np.zeros(6), np.zeros(6), 0.005)
    assert gripper == 0.04


def test_invalid_duplicate_motor_is_rejected():
    model = MotorModel()
    try:
        model.update([command(1), command(1)], np.zeros(7))
    except ValueError as error:
        assert "duplicate" in str(error)
    else:
        raise AssertionError("duplicate motor command was accepted")


def test_startup_hold_releases_after_first_enabled_arm_command():
    model = MotorModel()
    initial = np.full(6, 0.2)
    model.set_startup_hold(initial)
    efforts, _ = model.step(np.full(6, 0.1), np.zeros(6), 0.005)
    assert np.all(efforts > 0.0)
    model.update([command(1, position=0.1, kp=10.0)], np.zeros(7))
    assert not model.startup_hold_active
    efforts, _ = model.step(np.zeros(6), np.zeros(6), 0.005)
    assert efforts[0] == 1.0
    assert np.all(efforts[1:] == 0.0)


def test_position_servo_holds_spawn_pose_and_rate_limits_posvel():
    model = MotorModel()
    initial = np.asarray([0.1, 0.2, 0.3, -0.4, 0.0, 0.0])
    model.set_startup_hold(initial)
    targets, _ = model.position_step(np.zeros(6), 0.01)
    assert np.allclose(targets, initial)
    model.update(
        [command(2, "position_velocity", position=1.0, velocity=0.5)],
        np.r_[initial, 0.0],
    )
    targets, _ = model.position_step(initial, 0.01)
    assert np.isclose(targets[1], 0.205)
