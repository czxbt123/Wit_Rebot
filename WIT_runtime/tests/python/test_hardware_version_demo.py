from __future__ import annotations

import importlib.util
from pathlib import Path


ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / "WIT_commissioning/demos/04_Wit_rebot_get_version.py"
SPEC = importlib.util.spec_from_file_location("wit_get_version_demo", SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
SPEC.loader.exec_module(MODULE)


def test_parse_and_render_hardware_versions() -> None:
    raw = """
Got params SDK_version: v4.6.0
CANboard(1) version is: v4.8.8
motors[00]: id:01 v4.14.1
motors[01]: id:02 v4.14.1
motors[02]: id:03 v4.14.1
motors[03]: id:04 v4.14.1
motors[04]: id:05 v4.14.1
motors[05]: id:06 v4.14.1
motors[06]: id:07 v4.14.1
fun_v = 5, motor_min_v = 4.14.1, motor_max_v = 4.14.1
"""
    report = MODULE.parse_version_report(raw)
    assert report == {
        "sdk": "4.6.0",
        "canboards": {1: "4.8.8"},
        "motors": {index: "4.14.1" for index in range(1, 8)},
        "function_version": 5,
    }
    rendered = MODULE.render_report(report)
    assert "CANboard 1" in rendered
    assert "J7 夹爪" in rendered
    assert "未使能电机" in rendered
    rows = [line for line in rendered.splitlines() if line.startswith("J")]
    version_columns = {
        MODULE.display_width(line[:line.index("v4.14.1")]) for line in rows
    }
    assert version_columns == {26}
