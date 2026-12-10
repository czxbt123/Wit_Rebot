from pathlib import Path

import yaml

from wit_rebot_sdk import LocalRuntime


def test_web_accessories_become_witd_payload_arguments(tmp_path):
    (tmp_path / "configs").mkdir()
    (tmp_path / "configs/active.yaml").write_text(
        "deployment: configs/deployment.yaml\n", encoding="utf-8"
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
    configuration = tmp_path / "web.yaml"
    configuration.write_text(yaml.safe_dump({
        "model": {"accessories": {
            "camera": {"enabled": True, "model": "gemini_pro_plus"},
            "finger_rings": {"enabled": False},
            "handle": {"enabled": False},
        }}
    }), encoding="utf-8")

    command = LocalRuntime(tmp_path, accessory_config=configuration).command()
    assert command[0] == str(executable)
    assert command[command.index("--payload-mass-kg") + 1] == "0.063"
    assert command[command.index("--payload-frame") + 1] == "camera_link"
    assert len(command[command.index("--payload-inertia-kg-m2") + 1].split(",")) == 9
