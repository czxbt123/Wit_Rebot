from pathlib import Path

import pytest

from WIT_tasks.backends import Backend, load_record
from WIT_tasks import __main__ as entry
from WIT_tasks import pick


@pytest.mark.parametrize("backend", ["mujoco", "gazebo", "isaac"])
def test_simulation_cannot_default_to_hardware(backend):
    with pytest.raises(ValueError):
        Backend.select(backend, live=False, replay=False, record=None)
    route = Backend.select(backend, live=False, replay=False, record=Path("record"))
    assert route.simulator.startswith(backend + "@127.0.0.1:")
    with pytest.raises(ValueError):
        Backend.select(backend, live=True, replay=False, record=Path("record"))


def test_cli_defaults_are_unarmed(monkeypatch):
    monkeypatch.setattr(entry, "cli", lambda number, options: (number, options))
    for number in [14, 16, 17, 18]:
        assert entry.main([str(number)]) == (number, ["--backend", "preview"])
    assert Backend.select(None, live=False, replay=False, record=Path("record")).name == "preview"
    for live, record, replay in [(True, Path("record"), False), (False, None, True)]:
        with pytest.raises(ValueError):
            Backend.select("real", live=live, replay=replay, record=record)


def test_replay_rejects_wrong_calibration(tmp_path):
    (tmp_path / "banana.plan.json").write_text(
        '{"hand_eye_path":"d405/calibration/hand_eye.yaml","hand_eye_sha256":"stale"}')
    pose = tmp_path / "d405/calibration/hand_eye.yaml"
    pose.parent.mkdir(parents=True)
    pose.write_text("updated")
    with pytest.raises(ValueError, match="外参"):
        load_record(tmp_path, tmp_path, hand_eye=pose, graspnet=True, place=False, rerun=False)
    with pytest.raises(ValueError, match="目录"):
        load_record(tmp_path, tmp_path, hand_eye=tmp_path / "other.yaml",
                    graspnet=True, place=False, rerun=False)


@pytest.mark.parametrize("demo", [14, 16, 17, 18])
@pytest.mark.parametrize("variable", ["WTZN_ROS_SESSION_ID", "WTZN_WEB_ENDPOINT"])
def test_legacy_web_session_rejected_before_camera_or_mode_prompt(monkeypatch, variable, demo):
    monkeypatch.setenv(variable, "stale")
    monkeypatch.setattr(pick, "choose_control_mode", lambda: pytest.fail("mode prompt"))
    monkeypatch.setattr(pick, "selected_ht_camera", lambda: pytest.fail("camera access"))
    with pytest.raises(SystemExit, match=variable):
        pick.cli(demo, ["--backend", "real", "--moveit"])
