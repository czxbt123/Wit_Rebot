from __future__ import annotations

import numpy as np
import pytest

from WIT_mujoco.wit_mujoco.actions import SimulationRunner


@pytest.mark.parametrize("product_id", ["dm_rebot_v1", "panthera_ht_rebot_v1"])
def test_joint1_tracks_position_target(product_id: str) -> None:
    runner = SimulationRunner(product_id)
    assert runner.controller is not None
    target = runner.controller.current_positions(runner.data)
    target[0] = 0.2
    runner.controller.set_target(target)
    runner.run(1.5, viewer=False)
    assert abs(runner.arm_positions()[0] - 0.2) < 0.01


def test_controller_rejects_unknown_joint() -> None:
    runner = SimulationRunner("dm_rebot_v1")
    assert runner.controller is not None
    with pytest.raises(KeyError, match="未知关节"):
        runner.controller.set_target({"joint99": 0.1})


def test_controller_rejects_out_of_range_target() -> None:
    runner = SimulationRunner("panthera_ht_rebot_v1")
    assert runner.controller is not None
    with pytest.raises(ValueError, match="超出范围"):
        runner.controller.set_target({"joint2": -0.1})


def test_controller_clamps_machine_epsilon_at_joint_limit() -> None:
    runner = SimulationRunner("panthera_ht_rebot_v1")
    assert runner.controller is not None
    runner.controller.set_target({"joint2": -1e-8})
    assert runner.controller.target_qpos[1] == 0.0


def test_panthera_dynamic_gripper_tracks_ros_opening_coordinate() -> None:
    runner = SimulationRunner("panthera_ht_rebot_v1")
    assert runner.has_gripper
    positions, _velocities, _efforts = runner.gripper_state()
    assert positions[0] == pytest.approx(0.0, abs=1e-8)
    runner.set_gripper_opening(0.0)
    runner.run(0.8, viewer=False)
    positions, velocities, efforts = runner.gripper_state()
    assert positions[0] < 1e-4
    assert positions[1] == pytest.approx(-positions[0], abs=1e-8)
    assert velocities[1] == pytest.approx(-velocities[0], abs=1e-8)
    assert efforts[1] == pytest.approx(-efforts[0], abs=1e-8)
