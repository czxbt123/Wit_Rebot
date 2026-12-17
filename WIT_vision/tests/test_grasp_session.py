"""Exercise control routing without creating a real terminal or connecting to witd."""

from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from WIT_vision.graspnet.tools import Wit_Rebot_grasp_execute as executor


@pytest.mark.parametrize("variable", ["WTZN_ROS_SESSION_ID", "WTZN_WEB_ENDPOINT"])
@pytest.mark.parametrize("mode", ["posvel", "mit"])
def test_old_terminal_never_falls_back_to_hardware(monkeypatch, variable, mode):
    monkeypatch.setenv(variable, "old-session")
    monkeypatch.setattr(executor.pexpect, "spawn", lambda *a, **kw: pytest.fail("second owner"))
    with pytest.raises(RuntimeError, match=variable):
        with executor.grasp_console(mode, None):
            pytest.fail("control acquired")
    with pytest.raises(RuntimeError, match=variable):
        executor.run_plan(SimpleNamespace(dry_run=False, confirm_unchanged_scene=True))


@pytest.mark.parametrize("mode, simulator", [("mit", None), ("posvel", "mujoco@127.0.0.1:9765")])
def test_standalone_starts_one_console_and_requests_home(monkeypatch, mode, simulator):
    for name in ("WTZN_ROS_SESSION_ID", "WTZN_WEB_ENDPOINT", "WIT_SIMULATOR_ENDPOINT"):
        monkeypatch.delenv(name, raising=False)
    console = Mock()
    console.expect.return_value = 1
    spawn = Mock(return_value=console)
    monkeypatch.setattr(executor.pexpect, "spawn", spawn)
    with executor.grasp_console(mode, None, simulator=simulator) as session:
        assert session is console
    spawn.assert_called_once()
    assert spawn.call_args.args[1] == [str(executor.CONSOLE), "--mode", mode]
    assert spawn.call_args.kwargs["env"].get("WIT_SIMULATOR_ENDPOINT") == simulator
    console.sendline.assert_called_once_with("q")
