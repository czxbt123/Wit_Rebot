"""Resolve a coherent product for CMake without persisting defaults in its cache."""
from pathlib import Path
import sys

import yaml


def resolve(root, selector):
    active = yaml.safe_load(selector.read_text(encoding="utf-8"))
    robot = yaml.safe_load((root / active["robot_profile"]).read_text(encoding="utf-8"))
    if robot["robot_model"] != active["product"]:
        raise ValueError("active product and robot_model disagree")
    deployment = yaml.safe_load((root / active["deployment"]).read_text(encoding="utf-8"))
    transport = deployment["runtime"]["transport"]["type"]
    expected = {"DM_native": "dm_usb2can_serial", "HIGH_TORQUE_native": "high_torque_sdk_serial"}
    if expected.get(robot["protocol"]) != transport:
        raise ValueError("deployment transport does not match robot protocol")
    profiles = {
        "ROBOT_PROFILE": active["robot_profile"],
        "CALIBRATION_PROFILE": active["calibration"],
        "DEPLOYMENT_PROFILE": active["deployment"],
        "DEFAULT_URDF_PATH": robot["description"]["urdf"],
        **{f"{key.upper()}_PROFILE": active["controllers"][key]
           for key in ("gravity", "mit", "posvel", "safety")},
    }
    for key, value in profiles.items():
        path = (root / value).resolve(strict=True)
        if key.endswith("_PROFILE"):
            doc = yaml.safe_load(path.read_text(encoding="utf-8"))
            if doc.get("profile", active["product"]) != active["product"]:
                raise ValueError(f"{path} does not match {active['product']}")
        yield key, path


if __name__ == "__main__":
    for name, path in resolve(Path(sys.argv[1]), Path(sys.argv[2])):
        print(f"WIT_{name}={path.as_posix()}")
