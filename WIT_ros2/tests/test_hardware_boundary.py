from __future__ import annotations

from pathlib import Path

import yaml


ROS_ROOT = Path(__file__).resolve().parents[1]
WORKSPACES = ROS_ROOT / "workspaces"


def test_active_workspaces_have_no_direct_hardware_packages() -> None:
    forbidden_packages = {
        "rebotarmcontroller",
        "hightorque_robot",
        "panthera_hardware",
        "panthera_sdk_control",
    }
    active_packages = {
        path.parent.name for path in WORKSPACES.glob("*/src/*/package.xml")
    }
    assert forbidden_packages.isdisjoint(active_packages)


def test_runtime_bridge_is_the_only_real_hardware_adapter() -> None:
    declaration = yaml.safe_load(
        (ROS_ROOT / "platform/Wit_Rebot_ROS2.yaml").read_text(encoding="utf-8")
    )
    assert declaration["direct_hardware_access"] is False
    assert declaration["hardware_owner"] == "WIT_runtime/witd"
    assert declaration["hardware_protocol"] == "WIT_RPC/1"
    assert declaration["runtime_bridge"] == "wit_runtime_ros2_control"

    bridge = WORKSPACES / "common/src/wit_runtime_ros2_control"
    source = (bridge / "src/system.cpp").read_text(encoding="utf-8")
    plugin = (bridge / "wit_runtime_ros2_control.xml").read_text(encoding="utf-8")
    assert "WIT_RPC/1" in source
    assert "MOVE_ARM_POSVEL" in source
    assert "HOLD " in source
    assert "EXIT home" in source
    assert "safe_home_velocity_limit" in source
    assert "wit_runtime_ros2_control/RuntimeSystem" in plugin


def test_active_sources_do_not_open_motor_transports() -> None:
    forbidden = (
        "/dev/tty",
        "libserialport",
        "reBotArm_control_py",
        "panthera_hardware/",
        "hightorque_robot::",
    )
    suffixes = {".py", ".cpp", ".hpp", ".h", ".xml", ".xacro", ".yaml"}
    for path in WORKSPACES.rglob("*"):
        if not path.is_file() or path.suffix not in suffixes:
            continue
        if any(part in {"build", "install", "log"} for part in path.parts):
            continue
        text = path.read_text(encoding="utf-8", errors="ignore")
        for token in forbidden:
            assert token not in text, f"{path} contains forbidden transport token {token}"


def test_ros2_does_not_link_control_implementations() -> None:
    """ROS2 adapts messages and trajectories; control equations stay below runtime."""
    forbidden = (
        "#include <wit/control/",
        '#include "wit/control/',
        "find_package(WIT_control",
        "<depend>WIT_control</depend>",
        "GravityClosedLoopController",
        "PinocchioGravityModel",
    )
    suffixes = {".py", ".cpp", ".hpp", ".h", ".xml", ".xacro", ".yaml", ".txt"}
    for path in WORKSPACES.rglob("*"):
        if not path.is_file() or path.suffix not in suffixes:
            continue
        if any(part in {"build", "install", "log"} for part in path.parts):
            continue
        text = path.read_text(encoding="utf-8", errors="ignore")
        for token in forbidden:
            assert token not in text, f"{path} duplicates control-layer dependency {token}"


def test_dm_ros_description_comes_from_canonical_package() -> None:
    assert not (
        WORKSPACES / "Wit_Rebot_DM/src/rebotarm_bringup/description"
    ).exists()
    cmake = (
        WORKSPACES / "common/src/wit_description_ros/CMakeLists.txt"
    ).read_text(encoding="utf-8")
    assert "WIT_description" in cmake
    assert "Wit_Rebot_DM.urdf" in cmake
