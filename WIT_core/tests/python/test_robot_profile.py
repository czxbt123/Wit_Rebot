from wit_core.config import (
    PROTOCOL_NAME,
    TRANSPORT_NAME,
    joint_config,
    load_calibration_profile,
    load_motor_defaults,
    load_robot_profile,
)

def test_canonical_product_mapping():
    profile = load_robot_profile()
    assert profile["protocol"] == "WIT_compatible" == PROTOCOL_NAME
    assert "transport" not in profile
    assert [joint["motor_id"] for joint in profile["joints"]] == list(range(1, 8))
    assert [joint["motor_model"] for joint in profile["joints"]] == (
        ["BT0511"] * 3 + ["BT0405"] * 4
    )
    assert all("protocol" not in joint for joint in profile["joints"])
    assert all("transport" not in joint for joint in profile["joints"])


def test_web_compatibility_view_keeps_canonical_identity():
    assert joint_config(1)["model"] == "BT0511"
    assert joint_config(4)["model"] == "BT0405"
    assert joint_config(7)["transport"] == TRANSPORT_NAME
    assert joint_config(4)["recommended_kp"] == 18.0
    assert joint_config(4)["direction"] == 1
    assert joint_config(4)["zero_offset"] == -0.0628


def test_root_profiles_keep_product_and_controller_parameters_separate():
    canonical = load_robot_profile()
    controller = load_motor_defaults()
    calibration = load_calibration_profile()
    assert canonical["_profile_path"].endswith(
        "configs/robots/wit_rebot_v1.yaml"
    )
    assert controller["_profile_path"].endswith(
        "configs/controllers/motor_defaults.yaml"
    )
    assert calibration["_profile_path"].endswith(
        "configs/calibrations/development_arm.yaml"
    )
    assert "recommended_kp" not in canonical["joints"][0]
    assert controller["joints"]["joint1"]["recommended_kp"] == 120.0
    assert "direction" not in canonical["joints"][0]
    assert calibration["joints"]["joint1"]["direction"] == 1
    assert calibration["verified_motor_parameters"]["joint4"][
        "position_loop_kp"
    ] == 4500.0
