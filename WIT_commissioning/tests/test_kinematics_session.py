import os
from pathlib import Path

import pytest

import WIT_commissioning.common.kinematics_session as module
from WIT_commissioning.common.kinematics_session import KinematicsSession


def _fake_runtime(path: Path) -> Path:
    script = path / "fake_witd.py"
    script.write_text(
        """#!/usr/bin/env python3
import sys
print('boot complete', flush=True)
print('WIT_EVENT READY', flush=True)
for line in sys.stdin:
    command = line.strip()
    if command in {'q', 'stop'}:
        break
    if command.startswith('phase '):
        print('Phase set: ' + command[6:], flush=True)
    elif command == 'state':
        print('当前 J1~J6 [°]: 0 10 20 30 40 50', flush=True)
    elif command.startswith('grasp '):
        print('J7 grasp result: HELD position=0.5 rad torque=0.2 Nm', flush=True)
    else:
        print('command complete: ' + command, flush=True)
    print('WIT_EVENT READY', flush=True)
""",
        encoding="utf-8",
    )
    script.chmod(0o755)
    return script


def test_machine_session_is_structured_and_keeps_terminal_text_out_of_api(
    tmp_path, monkeypatch
):
    (tmp_path / "configs").mkdir()
    (tmp_path / "configs/active.yaml").write_text("schema_version: 1\n")
    executable = _fake_runtime(tmp_path)
    monkeypatch.setattr(module, "kinematics_command", lambda *args, **kwargs: [str(executable)])
    monkeypatch.setattr(module, "witd_environment", lambda *args, **kwargs: os.environ.copy())

    with KinematicsSession(tmp_path, "posvel", safety_confirmed=True) as session:
        assert "boot complete" in session.startup_output
        assert "command complete" in session.move_joints(
            [0, 0, 0, 0, 0, 0], label="move", phase="move"
        )
        assert session.read_joints()[1] == pytest.approx(0.1745329252)
        assert "HELD" in session.close_until_contact("soft", 0.1)


def test_machine_session_requires_explicit_real_arm_confirmation(tmp_path):
    (tmp_path / "configs").mkdir()
    (tmp_path / "configs/active.yaml").write_text("schema_version: 1\n")
    with pytest.raises(PermissionError):
        KinematicsSession(tmp_path, "posvel")
