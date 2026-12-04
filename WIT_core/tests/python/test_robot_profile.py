from wit_core.config import (
    PROTOCOL_NAME,
    TRANSPORT_NAME,
    joint_config,
    load_calibration_profile,
    load_robot_profile,
)


def test_dm_product_mapping():
    profile = load_robot_profile()
    assert profile["protocol"] == "DM_native" == PROTOCOL_NAME
    assert [joint["motor_id"] for joint in profile["joints"]] == list(range(1, 8))
    assert [joint["motor_model"] for joint in profile["joints"]] == (
        ["J4340P"] * 3 + ["J4310"] * 4
    )


def test_web_view_uses_dm_identity_and_calibration():
    assert joint_config(1)["model"] == "J4340P"
    assert joint_config(4)["model"] == "J4310"
    assert joint_config(7)["transport"] == TRANSPORT_NAME
    assert joint_config(4)["direction"] == 1
    assert joint_config(4)["zero_offset"] == 0.0


def test_root_profiles_are_dm_profiles():
    assert load_robot_profile()["_profile_path"].endswith(
        "configs/robots/Wit_Rebot_DM_v1.yaml"
    )
    assert load_calibration_profile()["_profile_path"].endswith(
        "configs/calibrations/Wit_Rebot_DM_arm.yaml"
    )
