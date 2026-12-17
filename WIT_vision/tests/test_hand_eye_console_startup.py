"""Exercise the actual two-prompt protocol without launching a robot runtime."""

from pathlib import Path
import runpy
import sys

import pexpect
import pytest


TOOL = Path(__file__).resolve().parents[1] / "camera/geminiproplus/tools/Wit_Rebot_hand_eye_execute.py"
start_console = runpy.run_path(str(TOOL))["_start_console"]


@pytest.mark.parametrize("ready", [False, True])
def test_startup_keeps_first_error_and_detaches_log(tmp_path, ready):
    program = 'input("按回车启动（输入 q 取消）> ")\n'
    if ready:
        program += 'input("WIT> ")'
    else:
        program += 'print("witd: test failure")\nprint("usage: " + "x" * 5000)\nexit(1)'
    path = tmp_path / "run/console_startup.log"
    with pexpect.spawn(sys.executable, ["-c", program], encoding="utf-8", timeout=3) as child:
        if ready:
            start_console(child, path)
            assert "WIT> " in path.read_text()
        else:
            with pytest.raises(SystemExit, match="witd: test failure") as exc:
                start_console(child, path)
            assert "usage:" not in str(exc.value)
            assert "usage:" in path.read_text()
        assert child.logfile_read is None
