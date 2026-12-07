import json
import socket

import numpy as np

from wit_isaac_sim.motor_bridge import MotorModel, MotorServer, PROTOCOL_NAME


def test_motor_model_matches_wit_semantics():
    model = MotorModel()
    model.update(
        [
            {
                "id": 1,
                "enabled": True,
                "mode": "mit",
                "position": 1.0,
                "velocity": 0.0,
                "kp": 20.0,
                "kd": 0.0,
                "torque_ff": 0.0,
                "torque_limit": 3.0,
            },
            {
                "id": 7,
                "enabled": True,
                "mode": "position_velocity",
                "position": 2.0,
                "velocity": 1.0,
                "kp": 0.0,
                "kd": 0.0,
                "torque_ff": 0.0,
                "torque_limit": 1.0,
            },
        ],
        np.zeros(7),
    )
    effort, gripper = model.step(np.zeros(6), np.zeros(6), 0.005)
    assert effort[0] == 3.0
    assert gripper == 0.04
    assert model.statuses() == [1, 0, 0, 0, 0, 0, 1]


def test_motor_model_accepts_product_posvel_gains():
    model = MotorModel(
        [500.0, 1500.0, 1000.0, 150.0, 80.0, 50.0],
        [60.0, 96.0, 76.0, 18.0, 10.0, 7.0],
    )
    np.testing.assert_allclose(model.posvel_kp, [500, 1500, 1000, 150, 80, 50])
    np.testing.assert_allclose(model.posvel_kd, [60, 96, 76, 18, 10, 7])


def test_motor_model_exposes_posvel_drive_reference():
    model = MotorModel()
    model.update(
        [
            {
                "id": 3,
                "enabled": True,
                "mode": "position_velocity",
                "position": 0.5,
                "velocity": 0.2,
                "kp": 0.0,
                "kd": 0.0,
                "torque_ff": 0.0,
                "torque_limit": 10.0,
            }
        ],
        np.asarray([0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 0.0]),
    )
    model.step(np.zeros(6), np.zeros(6), 0.01)
    enabled, modes, references = model.arm_drive_state()
    assert enabled.tolist() == [False, False, True, False, False, False]
    assert modes[2] == "position_velocity"
    assert np.isclose(references[2], 0.102)
    commands = model.arm_commands_snapshot()
    assert np.isclose(commands["position"][2], 0.5)
    assert np.isclose(commands["velocity"][2], 0.2)


def test_server_handshake_uses_shared_protocol():
    server = MotorServer("127.0.0.1", 0, "test_product", lambda request: {})
    server.start()
    assert server.socket is not None
    port = server.socket.getsockname()[1]
    try:
        with socket.create_connection(("127.0.0.1", port), timeout=1.0) as connection:
            connection.sendall(
                b'{"command":"hello","schema_version":1,"product_id":"test_product"}\n'
            )
            response = json.loads(connection.makefile("r").readline())
        assert response["ok"] is True
        assert response["protocol"] == PROTOCOL_NAME
        assert response["motor_count"] == 7
    finally:
        server.stop()
