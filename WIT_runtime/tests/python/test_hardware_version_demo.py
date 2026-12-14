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


def test_tutorial_python_layouts_are_discovered() -> None:
    helper_path = (
        ROOT / "WIT_commissioning/common/python_environment.py"
    )
    helper_spec = importlib.util.spec_from_file_location(
        "wit_python_environment", helper_path
    )
    helper = importlib.util.module_from_spec(helper_spec)
    assert helper_spec.loader is not None
    helper_spec.loader.exec_module(helper)
    candidates = helper._candidate_pythons(Path("/data/baitian/WIT_rebot"))
    assert Path("/data/baitian/WIT_rebot/WIT_web/.venv/bin/python") in candidates
    assert Path("/data/baitian/miniforge3/envs/wit-rebot/bin/python") in candidates


def test_witd_registers_the_read_only_hardware_info_mode() -> None:
    source = (ROOT / "WIT_runtime/src/witd_main.cpp").read_text(encoding="utf-8")
    assert "hardware_info," in source
    assert 'argument == "--hardware-info"' in source
    assert "options.mode == Mode::hardware_info" in source
    assert "openHardware(options)" in source
