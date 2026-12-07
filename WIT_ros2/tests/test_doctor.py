from __future__ import annotations

from pathlib import Path

from WIT_ros2.wit_ros2.doctor import collect_checks


def test_doctor_reports_missing_required_files(tmp_path: Path) -> None:
    checks = collect_checks(tmp_path, "ros2")

    assert any(check.name == "活动配置" and check.level == "FAIL" for check in checks)
    assert any(check.name == "ROS 2 工作区" and check.level == "FAIL" for check in checks)


def test_all_treats_optional_simulators_as_warnings(tmp_path: Path) -> None:
    checks = collect_checks(tmp_path, "all")

    optional = {check.name: check.level for check in checks if check.name in {"MuJoCo", "Gazebo", "Isaac Sim"}}
    assert all(level in {"OK", "WARN"} for level in optional.values())


def test_camera_submodules_are_optional_but_actionable(tmp_path: Path) -> None:
    checks = collect_checks(tmp_path, "all")
    camera = next(check for check in checks if check.name == "相机 SDK 子模块")

    assert camera.level == "WARN"
    assert "git submodule update --init --recursive" in camera.detail
