"""Robot-profile selection shared by Python kinematics and visualization."""

from pathlib import Path

import yaml

from wit_pinocchio.kinematics import robot_model


PROJECT_ROOT = Path(__file__).resolve().parents[3]


def test_default_profile_follows_active_yaml(monkeypatch):
    monkeypatch.delenv("WIT_ROBOT_PROFILE", raising=False)
    active = yaml.safe_load(
        (PROJECT_ROOT / "configs/active.yaml").read_text(encoding="utf-8")
    )
    expected = (PROJECT_ROOT / active["robot_profile"]).resolve()

    assert robot_model._resolve_profile_path() == expected
    assert robot_model.get_robot_profile()["robot_model"] == active["product"]


def test_environment_profile_explicitly_overrides_active_yaml(monkeypatch):
    dm_profile = PROJECT_ROOT / "configs/robots/Wit_Rebot_DM_v1.yaml"
    monkeypatch.setenv("WIT_ROBOT_PROFILE", str(dm_profile))

    assert robot_model._resolve_profile_path() == dm_profile.resolve()
    assert robot_model.get_robot_profile()["robot_model"] == "DM_REBOT_V1"
