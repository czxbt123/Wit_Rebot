from __future__ import annotations

import mujoco
import numpy as np
import pytest

from WIT_mujoco.wit_mujoco.actions.runner import SimulationRunner
from WIT_mujoco.wit_mujoco.actions.server import LocalControlServer


def _motor_commands(
    *, enabled: bool, mode: str, positions: list[float]
) -> list[dict]:
    return [
        {
            "id": index + 1,
            "enabled": enabled,
            "mode": mode,
            "position": position,
            "velocity": 1.0,
            "kp": 60.0,
            "kd": 6.0,
            "torque_ff": 0.0,
            "torque_limit": 36.0,
        }
        for index, position in enumerate(positions)
    ]


def test_control_server_reports_loaded_product_and_ranges() -> None:
    runner = SimulationRunner("dm_rebot_v1")
    server = LocalControlServer(runner, port=0)
    status = server._execute({"command": "status"})
    assert status["product"] == "dm_rebot_v1"
    assert status["joint_names"] == [f"joint{i}" for i in range(1, 7)]
    assert len(status["joint_ranges"]) == 6


def test_control_server_bridge_handshake_and_exchange() -> None:
    runner = SimulationRunner("dm_rebot_v1")
    server = LocalControlServer(runner, port=0)
    hello = server._execute(
        {
            "command": "hello",
            "schema_version": 1,
            "product_id": "dm_rebot_v1",
        }
    )
    assert hello["protocol"] == "WIT_SIMULATOR/1"
    assert hello["joint_names"] == [f"joint{i}" for i in range(1, 7)]

    target = [0.1, -0.2, -0.3, 0.0, 0.1, 0.0]
    state = server._execute(
        {
            "command": "exchange",
            "schema_version": 1,
            "product_id": "dm_rebot_v1",
            "sequence": 7,
            "positions": target,
        }
    )
    assert state["sequence"] == 7
    assert len(state["positions"]) == 6
    assert len(state["velocities"]) == 6
    assert len(state["efforts"]) == 6
    np.testing.assert_allclose(state["target"], target)


@pytest.mark.parametrize("closure, expected", [(0.0402, 0.0), (-0.0002, 0.04)])
def test_ht_hold_reenable_at_soft_gripper_limits(closure, expected) -> None:
    runner = SimulationRunner("wit_rebot_ht_v1")
    controller = LocalControlServer(runner, port=0).motor_controller
    commands = _motor_commands(enabled=True, mode="position_velocity", positions=[0.0] * 6 + [1.0])
    controller.update_commands(commands, runner.data)
    commands[-1]["enabled"] = False
    controller.update_commands(commands, runner.data)
    finger = controller._gripper_qpos_id
    runner.data.qpos[finger] = closure
    commands[-1].update(enabled=True, position=(0.04 - closure) / 0.02)
    controller.update_commands(commands, runner.data)
    controller.apply(runner.data, set_gripper_position=runner.set_gripper_opening)
    assert runner._gripper_target_opening == pytest.approx(expected)
    assert runner.data.qpos[finger] == closure
    with pytest.raises(ValueError):
        runner.set_gripper_opening(0.04 - closure)


def test_motor_exchange_tracks_mit_without_automatic_gravity_compensation() -> None:
    runner = SimulationRunner("wit_rebot_ht_v1")
    server = LocalControlServer(runner, port=0)
    target = [0.1, 0.7, 1.0, -0.3, 0.1, 0.0, 1.0]
    state = server._execute(
        {
            "command": "motor_exchange",
            "schema_version": 1,
            "product_id": "wit_rebot_ht_v1",
            "sequence": 3,
            "commands": _motor_commands(enabled=True, mode="mit", positions=target),
        }
    )
    assert state["sequence"] == 3
    assert state["statuses"] == [1] * 7
    for _ in range(1200):
        server.motor_controller.apply(
            runner.data, set_gripper_position=runner.set_gripper_opening
        )
        runner.apply_gripper()
        mujoco.mj_step(runner.model, runner.data)
    measured = server._execute({"command": "motor_state"})
    assert len(measured["positions"]) == 7
    # With no feed-forward the arm may sag under gravity, but the command must
    # visibly drive every arm axis toward its target.
    assert np.linalg.norm(np.asarray(measured["positions"][:6])) > 0.5
    assert measured["positions"][6] == pytest.approx(1.0, abs=0.06)


def test_disabled_motor_exchange_removes_arm_actuation() -> None:
    runner = SimulationRunner("wit_rebot_ht_v1")
    server = LocalControlServer(runner, port=0)
    before = runner.arm_positions().copy()
    server._execute(
        {
            "command": "motor_exchange",
            "commands": _motor_commands(
                enabled=False, mode="disabled", positions=[0.0] * 7
            ),
        }
    )
    for _ in range(300):
        server.motor_controller.apply(
            runner.data, set_gripper_position=runner.set_gripper_opening
        )
        runner.apply_gripper()
        mujoco.mj_step(runner.model, runner.data)
    after = runner.arm_positions()
    assert np.linalg.norm(after - before) > 1e-3
    assert server._execute({"command": "motor_state"})["statuses"] == [0] * 7


def test_control_server_rejects_wrong_bridge_product() -> None:
    runner = SimulationRunner("dm_rebot_v1")
    server = LocalControlServer(runner, port=0)
    with np.testing.assert_raises_regex(ValueError, "不一致"):
        server._execute(
            {
                "command": "hello",
                "schema_version": 1,
                "product_id": "wit_rebot_ht_v1",
            }
        )


def test_control_server_updates_target_and_resets_arm() -> None:
    runner = SimulationRunner("wit_rebot_ht_v1")
    server = LocalControlServer(runner, port=0)
    target = [0.1, 0.2, 0.3, 0.0, 0.0, 0.0]
    response = server._execute({"command": "set_target", "joints": target})
    np.testing.assert_allclose(response["target"], target)
    reset = server._execute({"command": "reset_arm"})
    np.testing.assert_allclose(reset["joints"], 0.0)


def test_wit_rebot_ht_server_exposes_gripper_and_object_state() -> None:
    runner = SimulationRunner("wit_rebot_ht_v1")
    server = LocalControlServer(runner, port=0)
    assert runner.gripper_state()[0][0] == pytest.approx(0.0, abs=1e-8)
    hello = server._execute(
        {
            "command": "hello",
            "schema_version": 1,
            "product_id": "wit_rebot_ht_v1",
        }
    )
    assert hello["gripper_joint_names"] == ["L_finger_joint", "R_finger_joint"]
    assert server._execute({"command": "set_gripper", "opening": 0.01})["opening"] == 0.01
    state = server._execute({"command": "object_state", "name": "red_cube"})
    np.testing.assert_allclose(state["position"], [0.27, 0.12, 0.017], atol=1e-6)


def test_wit_rebot_ht_scene_reset_restores_closed_gripper() -> None:
    runner = SimulationRunner("wit_rebot_ht_v1")
    server = LocalControlServer(runner, port=0)
    runner.set_gripper_opening(0.04)
    runner.run(0.8, viewer=False)
    assert runner.gripper_state()[0][0] > 0.039
    server._execute({"command": "reset_scene"})
    assert runner.gripper_state()[0][0] == pytest.approx(0.0, abs=1e-8)
    assert runner._gripper_target_opening == 0.0


def test_control_server_resets_entire_scene() -> None:
    runner = SimulationRunner("dm_rebot_v1")
    server = LocalControlServer(runner, port=0)
    initial_qpos = runner.data.qpos.copy()
    runner.data.qpos[:] += 0.1
    runner.data.qvel[:] = 1.0
    server._execute({"command": "reset_scene"})
    np.testing.assert_allclose(runner.data.qpos, initial_qpos)
    np.testing.assert_allclose(runner.data.qvel, 0.0)
