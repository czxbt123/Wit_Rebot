from pathlib import Path

import pytest
import yaml

from wit_core.config import (
    PROTOCOL_NAME,
    TRANSPORT_NAME,
    joint_config,
    load_calibration_profile,
    load_robot_profile,
)


ROOT = Path(__file__).resolve().parents[3]


@pytest.fixture
def dm(monkeypatch):
    monkeypatch.setenv("WIT_ROBOT_PROFILE", str(ROOT / "configs/robots/Wit_Rebot_DM_v1.yaml"))
    monkeypatch.setenv("WIT_CALIBRATION_PROFILE", str(ROOT / "configs/calibrations/Wit_Rebot_DM_arm.yaml"))


def test_dm_product_mapping(dm):
    profile = load_robot_profile()
    assert profile["protocol"] == "DM_native"
    assert [joint["motor_id"] for joint in profile["joints"]] == list(range(1, 8))
    assert [joint["motor_model"] for joint in profile["joints"]] == (
        ["J4340P"] * 3 + ["J4310"] * 4
    )


def test_web_view_uses_dm_identity_and_calibration(dm):
    assert joint_config(1)["model"] == "J4340P"
    assert joint_config(4)["model"] == "J4310"
    assert joint_config(7)["transport"] == "DM_USB2CAN_SERIAL"
    assert joint_config(4)["direction"] == 1
    assert joint_config(4)["zero_offset"] == 0.0


def test_explicit_dm_profiles(dm):
    assert load_robot_profile()["_profile_path"].endswith(
        "configs/robots/Wit_Rebot_DM_v1.yaml"
    )
    assert load_calibration_profile()["_profile_path"].endswith(
        "configs/calibrations/Wit_Rebot_DM_arm.yaml"
    )


def test_default_matches_active_product():
    active = yaml.safe_load((ROOT / "configs/active.yaml").read_text())
    assert load_robot_profile()["robot_model"] == active["product"]
    assert load_calibration_profile()["profile"] == active["product"]
    assert joint_config(7)["protocol"] == PROTOCOL_NAME
    assert joint_config(7)["transport"] == TRANSPORT_NAME


def test_reject_cross_product_calibration(dm, monkeypatch):
    monkeypatch.setenv("WIT_CALIBRATION_PROFILE", str(ROOT / "configs/calibrations/Wit_Rebot_HT_arm.yaml"))
    with pytest.raises(ValueError, match="do not match"):
        joint_config(1)
