from pathlib import Path

import yaml

from backend.local_runtime import LocalRuntime


def test_active_instance_accessories_become_witd_payload_arguments(tmp_path):
    (tmp_path / "configs/instances").mkdir(parents=True)
    (tmp_path / "configs/robots").mkdir(parents=True)
    (tmp_path / "WIT_description/urdf").mkdir(parents=True)
    (tmp_path / "configs/active.yaml").write_text(
        "product: WIT_REBOT_HT_V1\n"
        "deployment: configs/deployment.yaml\n"
        "robot_profile: configs/robots/robot.yaml\n"
        "instance: configs/instances/arm.yaml\n", encoding="utf-8"
    )
    (tmp_path / "configs/deployment.yaml").write_text(
        yaml.safe_dump({"runtime": {
            "executable": "bin/witd",
            "transport": {"type": "high_torque_sdk_serial"},
        }}),
        encoding="utf-8",
    )
    executable = tmp_path / "bin/witd"
    executable.parent.mkdir()
    executable.touch()
    (tmp_path / "configs/robots/robot.yaml").write_text(yaml.safe_dump({
        "description": {"accessories": "WIT_description/urdf/accessories.yaml"}
    }), encoding="utf-8")
    (tmp_path / "configs/instances/arm.yaml").write_text(yaml.safe_dump({
        "instance_id": "test_arm", "product": "WIT_REBOT_HT_V1",
        "accessories": {
            "camera": {"enabled": True, "model": "gemini_pro_plus"},
            "finger_rings": {"enabled": False},
            "handle": {"enabled": False},
        }
    }), encoding="utf-8")
    (tmp_path / "WIT_description/urdf/accessories.yaml").write_text(yaml.safe_dump({
        "camera_profiles": {"gemini_pro_plus": {
            "frame": "camera_link", "mass_kg": 0.063,
            "center_of_mass_m": [0, 0, 0],
            "inertia_kg_m2": [[0, 0, 0], [0, 0, 0], [0, 0, 0]],
        }},
        "parts": {},
    }), encoding="utf-8")

    command = LocalRuntime(tmp_path).command()
    assert command[0] == str(executable)
    assert command[command.index("--payload-mass-kg") + 1] == "0.063"
    assert command[command.index("--payload-frame") + 1] == "camera_link"
    assert len(command[command.index("--payload-inertia-kg-m2") + 1].split(",")) == 9
