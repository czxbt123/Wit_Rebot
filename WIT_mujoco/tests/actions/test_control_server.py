from __future__ import annotations

import numpy as np
import pytest

from WIT_mujoco.wit_mujoco.actions.runner import SimulationRunner
from WIT_mujoco.wit_mujoco.actions.server import LocalControlServer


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
    assert hello["protocol"] == "WIT_MUJOCO/1"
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


def test_control_server_rejects_wrong_bridge_product() -> None:
    runner = SimulationRunner("dm_rebot_v1")
    server = LocalControlServer(runner, port=0)
    with np.testing.assert_raises_regex(ValueError, "不一致"):
        server._execute(
            {
                "command": "hello",
                "schema_version": 1,
                "product_id": "panthera_ht_rebot_v1",
            }
        )


def test_control_server_updates_target_and_resets_arm() -> None:
    runner = SimulationRunner("panthera_ht_rebot_v1")
    server = LocalControlServer(runner, port=0)
    target = [0.1, 0.2, 0.3, 0.0, 0.0, 0.0]
    response = server._execute({"command": "set_target", "joints": target})
    np.testing.assert_allclose(response["target"], target)
    reset = server._execute({"command": "reset_arm"})
    np.testing.assert_allclose(reset["joints"], 0.0)


def test_panthera_server_exposes_gripper_and_object_state() -> None:
    runner = SimulationRunner("panthera_ht_rebot_v1")
    server = LocalControlServer(runner, port=0)
    assert runner.gripper_state()[0][0] == pytest.approx(0.0, abs=1e-8)
    hello = server._execute(
        {
            "command": "hello",
            "schema_version": 1,
            "product_id": "panthera_ht_rebot_v1",
        }
    )
    assert hello["gripper_joint_names"] == ["L_finger_joint", "R_finger_joint"]
    assert server._execute({"command": "set_gripper", "opening": 0.01})["opening"] == 0.01
    state = server._execute({"command": "object_state", "name": "red_cube"})
    np.testing.assert_allclose(state["position"], [0.27, 0.12, 0.055], atol=1e-6)


def test_panthera_scene_reset_restores_closed_gripper() -> None:
    runner = SimulationRunner("panthera_ht_rebot_v1")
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
