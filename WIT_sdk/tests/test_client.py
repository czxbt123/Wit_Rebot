from __future__ import annotations

import json
import socketserver
import threading

import pytest

from wit_rebot_sdk import WitRebotClient, WitRebotError
from wit_rebot_sdk.cli import main


class _Handler(socketserver.StreamRequestHandler):
    def handle(self):
        while line := self.rfile.readline():
            command = line.decode().strip()
            self.server.commands.append(command)
            if command == "HELLO":
                payload = {"ok": True, "service": "witd", "protocol": "WIT_RPC/1"}
            elif command.startswith("GRIPPER"):
                payload = {"ok": True, "gripper": {"active": False, "success": True}}
            elif command.startswith(("PREPARE", "COMMAND", "MOVE ")):
                payload = {"ok": True, "motor": {"motor_id": 1}}
            else:
                payload = {
                    "ok": True, "state": "ready", "backend": "high_torque",
                    "fault": "", "motors": [{"motor_id": 1, "position": 0.1}],
                    "task": {},
                }
            self.wfile.write((json.dumps(payload) + "\n").encode())


@pytest.fixture()
def endpoint():
    server = socketserver.ThreadingTCPServer(("127.0.0.1", 0), _Handler)
    server.commands = []
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        yield f"127.0.0.1:{server.server_address[1]}", server.commands
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)


def test_state_and_motion_use_wit_rpc_without_ros(endpoint):
    address, commands = endpoint
    with WitRebotClient(address) as robot:
        assert robot.metadata["protocol"] == "WIT_RPC/1"
        assert robot.state().motor(1)["position"] == 0.1
        robot.enable_hold(0.3, safety_confirmed=True)
        robot.move_joints_posvel([0, 0.1, 0.2, 0.3, 0.4, 0.5], 0.4)
        robot.move_joints_mit(
            [0, 0.1, 0.2, 0.3, 0.4, 0.5],
            [1, 2, 3, 4, 5, 6],
            [0.1, 0.2, 0.3, 0.4, 0.5, 0.6],
        )
        assert robot.grasp()["success"] is True
    assert commands[0] == "HELLO"
    assert "HOLD 0.3" in commands
    assert any(command.startswith("MOVE_ARM_POSVEL ") for command in commands)
    assert any(command.startswith("MOVE_ARM_MIT ") for command in commands)


def test_enabling_requires_explicit_safety_confirmation(endpoint):
    address, _commands = endpoint
    with WitRebotClient(address) as robot:
        with pytest.raises(WitRebotError, match="safety_confirmed"):
            robot.enable_hold()


def test_remote_endpoint_is_rejected():
    with pytest.raises(ValueError, match="local hardware service"):
        WitRebotClient._address("192.168.1.10:8765")


def test_cli_reads_the_same_runtime_without_ros(endpoint, capsys):
    address, _commands = endpoint
    assert main(["--endpoint", address, "state"]) == 0
    assert "runtime=ready backend=high_torque" in capsys.readouterr().out
