from __future__ import annotations

import subprocess
import sys
from importlib.metadata import version
from pathlib import Path

from test_rpc_client import rpc_server

BRIDGE = Path(__file__).resolve().parents[1]


def simulated_arm(role):
    state = "ready"

    def respond(command):
        nonlocal state
        if command == "HELLO":
            return {
                "ok": True,
                "service": "witd",
                "protocol": "WIT_RPC/1",
                "instance_id": f"panthera_{role}",
                "features": ["follow_mit_v2"],
            }
        if command.startswith("DEMO START GRAVITY ") or command == "HOLD 0.2 mit":
            state = "active"
        if command in {"DEMO STOP disable", "EXIT disable"}:
            state = "ready"
        return {
            "ok": True,
            "state": state,
            "motors": [
                {
                    "motor_id": axis,
                    "online": True,
                    "position": 0.1,
                    "velocity": 0.0,
                    "feedback_age_ms": 0,
                }
                for axis in range(1, 8)
            ],
        }

    return respond


def test_lerobot070_uses_atomic_mit_follow_and_disables_both_arms(tmp_path):
    assert version("lerobot") == "0.7.0"
    with rpc_server(simulated_arm("leader")) as leader, rpc_server(
        simulated_arm("follower")
    ) as follower:
        result = subprocess.run(
            [
                sys.executable,
                "-c",
                "from wit_panthera_lerobot.cli import teleoperate_main; teleoperate_main()",
                "--teleop.type=wit_panthera_leader",
                f"--teleop.port={leader.server_address[1]}",
                f"--teleop.calibration_dir={tmp_path / 'leader'}",
                "--teleop.control_confirmed=true",
                "--robot.type=wit_panthera_follower",
                f"--robot.port={follower.server_address[1]}",
                f"--robot.calibration_dir={tmp_path / 'follower'}",
                "--robot.control_confirmed=true",
                "--fps=60",
                "--teleop_time_s=0.12",
                "--display_data=false",
            ],
            cwd=BRIDGE,
            capture_output=True,
            text=True,
            timeout=45,
        )
        assert result.returncode == 0, result.stdout + result.stderr

        assert "DEMO START GRAVITY free 1,2,3,4,5,6 0" in leader.commands
        assert "HOLD 0.2 mit" in follower.commands
        follow = [command for command in follower.commands if command.startswith("FOLLOW_MIT ")]
        assert follow
        assert all(len(command.split()) == 29 for command in follow)
        assert not any(command.startswith("MOVE 7 ") for command in follower.commands)
        assert leader.commands[-1] == "DEMO STOP disable"
        assert follower.commands[-1] == "EXIT disable"
