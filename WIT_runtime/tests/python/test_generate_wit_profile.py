"""Offline checks for canonical runtime profile generation."""

from __future__ import annotations

import copy
import importlib.util
from pathlib import Path

import pytest


ROOT = Path(__file__).resolve().parents[3]
GENERATOR_PATH = ROOT / "WIT_runtime/cmake/generate_wit_profile.py"
SPEC = importlib.util.spec_from_file_location("generate_wit_profile", GENERATOR_PATH)
assert SPEC is not None and SPEC.loader is not None
GENERATOR = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(GENERATOR)


def load_wit_rebot_ht_profiles() -> tuple[dict, ...]:
    return (
        GENERATOR.load_yaml(ROOT / "configs/robots/Wit_Rebot_HT_v1.yaml"),
        GENERATOR.load_yaml(ROOT / "configs/calibrations/Wit_Rebot_HT_arm.yaml"),
        GENERATOR.load_yaml(
            ROOT / "configs/controllers/Wit_Rebot_HT/gravity.yaml"
        ),
        GENERATOR.load_yaml(ROOT / "configs/controllers/Wit_Rebot_HT/mit.yaml"),
        GENERATOR.load_yaml(
            ROOT / "configs/controllers/Wit_Rebot_HT/posvel.yaml"
        ),
        GENERATOR.load_yaml(
            ROOT / "configs/controllers/Wit_Rebot_HT/safety.yaml"
        ),
        GENERATOR.load_yaml(
            ROOT / "configs/deployments/Wit_Rebot_HT_linux.yaml"
        ),
    )


def test_wit_rebot_ht_profile_generates_vendor_neutral_runtime_data() -> None:
    profiles = load_wit_rebot_ht_profiles()
    output = GENERATOR.generate(*profiles)

    assert '"high_torque_sdk_serial"' in output
    assert '"/dev/ttyACM"' in output
    assert "4000000" in output
    assert '"5047_36_2"' in output
    assert '"6056_36"' in output
    assert '"4438_30"' in output
    assert '"3536_32"' in output
    assert "return {1, 2, 3, 4, 5, 6};" in output
    assert "JointPdExecution::drive_side" in output
    assert "{40.0, 60.0, 100.0, 18.0, 15.0, 15.0}" in output
    assert "{3.0, 4.0, 5.0, 2.0, 0.2, 0.2}" in output
    assert "{-0.333, -0.463, -0.745, -0.113, -0.166, -0.16}" in output
    assert "{0.362, 0.204, 0.903, 0.473, 0.195, 0.255}" in output
    assert "{4.0, 10.0, 20.0, 6.0, 2.0, 1.0}" in output
    assert "{0.5, 0.5, 1.0, 0.6, 0.3, 0.3}" in output
    assert "config.kd = {0.5, 1.0, 1.0, 0.4, 0.4, 0.2};" in output
    assert "config.preload_target_scales = false;" in output
    assert "config.scale_ramp_per_s = 2.0;" in output
    assert "config.j4_auto_lock = false;" in output


def test_high_torque_motor_models_remain_strings() -> None:
    robot = load_wit_rebot_ht_profiles()[0]

    assert robot["joints"][0]["motor_model"] == "5047_36_2"
    assert robot["joints"][3]["motor_model"] == "5047_36_2"
    assert robot["joints"][6]["motor_model"] == "3536_32"


def test_unknown_transport_is_rejected() -> None:
    profiles = list(load_wit_rebot_ht_profiles())
    bad_deployment = copy.deepcopy(profiles[-1])
    bad_deployment["runtime"]["transport"]["type"] = "typo_transport"
    profiles[-1] = bad_deployment

    with pytest.raises(ValueError, match="typo_transport"):
        GENERATOR.generate(*profiles)


def test_controller_profile_must_match_robot() -> None:
    profiles = list(load_wit_rebot_ht_profiles())
    bad_gravity = copy.deepcopy(profiles[2])
    bad_gravity["profile"] = "WRONG_PRODUCT"
    profiles[2] = bad_gravity

    with pytest.raises(ValueError, match="gravity profile"):
        GENERATOR.generate(*profiles)


def test_unknown_pd_execution_is_rejected() -> None:
    profiles = list(load_wit_rebot_ht_profiles())
    bad_mit = copy.deepcopy(profiles[3])
    bad_mit["pd_execution"] = "vendor_magic"
    profiles[3] = bad_mit

    with pytest.raises(ValueError, match="pd_execution"):
        GENERATOR.generate(*profiles)


def test_gravity_j4_auto_lock_must_be_boolean() -> None:
    profiles = list(load_wit_rebot_ht_profiles())
    bad_gravity = copy.deepcopy(profiles[2])
    bad_gravity["j4_auto_lock"] = "false"
    profiles[2] = bad_gravity

    with pytest.raises(ValueError, match="j4_auto_lock"):
        GENERATOR.generate(*profiles)


def test_gravity_preload_must_be_boolean() -> None:
    profiles = list(load_wit_rebot_ht_profiles())
    bad_gravity = copy.deepcopy(profiles[2])
    bad_gravity["preload_full_gravity"] = "true"
    profiles[2] = bad_gravity

    with pytest.raises(ValueError, match="preload_full_gravity"):
        GENERATOR.generate(*profiles)


def test_gravity_startup_ramp_must_be_positive() -> None:
    profiles = list(load_wit_rebot_ht_profiles())
    bad_gravity = copy.deepcopy(profiles[2])
    bad_gravity["startup_ramp_s"] = 0.0
    profiles[2] = bad_gravity

    with pytest.raises(ValueError, match="startup_ramp_s"):
        GENERATOR.generate(*profiles)

