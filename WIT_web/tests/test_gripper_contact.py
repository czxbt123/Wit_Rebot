import pytest

from backend.services.gripper_contact import grasp_diagnostic_payload


def snapshot(**overrides):
    values = {
        "start_position_rad": 1.2268,
        "target_position_rad": 0.40,
        "measured_position_rad": 0.46,
        "velocity_rad_s": 0.01,
        "torque_nm": 0.08,
        "required_travel_rad": 0.475,
        "required_lag_rad": 0.005,
        "required_torque_nm": 0.10,
        "contact_since": None,
        "now": 22.0,
    }
    values.update(overrides)
    return grasp_diagnostic_payload(**values)


def test_timeout_snapshot_names_each_unmet_held_gate():
    result = snapshot()
    assert result["grasp_target_position_rad"] == 0.40
    assert result["grasp_measured_position_rad"] == 0.46
    assert result["grasp_closure_travel_rad"] == pytest.approx(0.7668)
    assert result["grasp_unmet_criteria"] == ["torque_rise", "contact_dwell"]


def test_held_requires_every_gate_and_contact_dwell():
    result = snapshot(
        torque_nm=0.12,
        contact_since=21.8,
    )
    assert all(result["grasp_held_criteria"].values())
    assert result["grasp_unmet_criteria"] == []
