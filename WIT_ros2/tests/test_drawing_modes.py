"""Offline checks for Demo 12/13 mode routing. Never start a controller."""

from types import SimpleNamespace

import pytest

from WIT_commissioning.common import moveit_demo


@pytest.mark.parametrize(("choice", "mode"), [
    ([], "preview"),
    (["--preview"], "preview"),
    (["--sim"], "simulation"),
    (["--real"], "real"),
])
def test_drawing_mode_and_ros_parameters(choice, mode):
    flags = ["-p", "text:=WIT", "--param", "width:=0.075"]
    assert moveit_demo.drawing_arguments(choice + ["--ros-args", *flags]) == [
        "--ros-args", "-p", f"drawing_mode:={mode}", *flags,
    ]


@pytest.mark.parametrize("arguments", [
    ["--sim", "--real"],
    ["--real", "--real"],
    ["--preview", "--sim"],
    ["--reall"],
    ["--ros-args", "-p", "drawing_mode:=real"],
    ["--sim", "--ros-args", "-p", "draw_heart:drawing_mode:=real"],
    ["--ros-args", "--param", "direct_ht:=true"],
    ["--ros-args", "--params-file", "unexpected.yaml"],
    ["--real", "--ros-args", "-r", "/controller_manager:=/other"],
    ["--ros-args", "-p", "width:=0.1", "--real"],
    ["--ros-args", "-p"],
])
def test_drawing_rejects_ambiguous_or_overridden_modes(arguments):
    with pytest.raises(ValueError):
        moveit_demo.drawing_arguments(arguments)


@pytest.mark.parametrize("target", sorted(moveit_demo.DRAWING_TARGETS))
def test_old_binaries_cannot_execute_the_default_preview(tmp_path, monkeypatch, target):
    binary = tmp_path / "lib" / "wit_rebot_ht_moveit_commander" / target
    binary.parent.mkdir(parents=True)
    binary.write_bytes(b"old build")
    binary.chmod(0o755)
    monkeypatch.setattr(
        moveit_demo.subprocess, "run",
        lambda *args, **kwargs: SimpleNamespace(returncode=0, stdout=str(tmp_path)),
    )
    preview = moveit_demo.drawing_arguments([])
    assert preview[-1] == "drawing_mode:=preview"
    with pytest.raises(RuntimeError, match="run.py build"):
        moveit_demo.demo_command(target, preview, {})
    binary.write_bytes(b"\0WIT_DRAWING_MODE_V1\0")
    with pytest.raises(RuntimeError, match="run.py build"):
        moveit_demo.demo_command(target, preview, {})
    binary.write_bytes(b"\0WIT_DRAWING_MODE_V2\0")
    assert moveit_demo.demo_command(target, preview, {}) == [str(binary), *preview]


def test_drawing_speed_uses_commissioning_only(tmp_path, monkeypatch):
    (tmp_path / "configs").mkdir()
    (tmp_path / "configs/active.yaml").write_text("commissioning: tuning.yaml\n")
    monkeypatch.setattr(moveit_demo, "ROOT", tmp_path)
    config = tmp_path / "tuning.yaml"
    fields = """
drawing:
  joint_velocity_rad_s: 0.7
  drawing_speed_m_s: 0.08
  lift_speed_m_s: 0.03
  corner_acceleration_m_s2: 1.0
  trace_error_m: 0.002
"""
    config.write_text(fields)
    assert moveit_demo.drawing_settings()["joint_velocity_rad_s"] == 0.7
    for bad in ["0", "-2", ".nan", ".inf", "true"]:
        config.write_text(fields.replace("0.7", bad))
        with pytest.raises(ValueError, match="joint_velocity_rad_s"):
            moveit_demo.drawing_settings()
    for bad_config in ("", "drawing: [", "drawing: []", "drawing: {}"):
        config.write_text(bad_config)
        with pytest.raises(ValueError, match="drawing"):
            moveit_demo.drawing_settings()
