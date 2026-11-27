from __future__ import annotations

import subprocess

import pytest

from WIT_ros2.wit_ros2.cli import (
    _require_entrypoint_dependencies,
    _restore_ros_pythonpath,
    _sanitize_ros_build_environment,
    build_parser,
)


def test_run_product_defaults_to_wit() -> None:
    args = build_parser().parse_args(["run", "--entrypoint", "moveit"])

    assert args.product == "panthera_ht_rebot_v1"
    assert args.entrypoint == "moveit"


@pytest.mark.parametrize("command", ["validate", "build", "test"])
def test_noninteractive_commands_default_to_wit(command: str) -> None:
    args = build_parser().parse_args([command])

    assert args.product == "panthera_ht_rebot_v1"


def test_restore_ros_pythonpath_after_repository_override() -> None:
    environment = _restore_ros_pythonpath(
        {
            "AMENT_PREFIX_PATH": "/opt/ros/humble:/tmp/example_install",
            "PYTHONPATH": "WIT_ros2",
        }
    )

    entries = environment["PYTHONPATH"].split(":")
    version = subprocess.run(
        ["/usr/bin/python3", "-c", "import sys; print(f'python{sys.version_info.major}.{sys.version_info.minor}')"],
        check=True,
        capture_output=True,
        text=True,
    ).stdout.strip()
    assert f"/opt/ros/humble/lib/{version}/site-packages" in entries
    assert f"/opt/ros/humble/local/lib/{version}/dist-packages" in entries
    assert "WIT_ros2" in entries


def test_sanitize_ros_build_environment_removes_conda_prefixes(monkeypatch) -> None:
    monkeypatch.setattr("WIT_ros2.wit_ros2.cli.sys.prefix", "/opt/example-conda")
    environment = _sanitize_ros_build_environment(
        {
            "PATH": "/opt/example-conda/bin:/usr/local/bin:/usr/bin",
            "LD_LIBRARY_PATH": "/opt/example-conda/lib:/opt/ros/humble/lib",
            "CMAKE_PREFIX_PATH": "/opt/example-conda:/opt/ros/humble",
            "CONDA_PREFIX": "/opt/example-conda",
        },
        "humble",
    )

    assert environment["PATH"].split(":")[:3] == [
        "/opt/ros/humble/bin",
        "/usr/bin",
        "/bin",
    ]
    assert "/opt/example-conda/bin" not in environment["PATH"]
    assert environment["LD_LIBRARY_PATH"] == "/opt/ros/humble/lib"
    assert environment["CMAKE_PREFIX_PATH"] == "/opt/ros/humble"
    assert "CONDA_PREFIX" not in environment


def test_display_dependency_error_contains_install_command(monkeypatch) -> None:
    class MissingPackage:
        returncode = 1

    monkeypatch.setattr(
        "WIT_ros2.wit_ros2.cli.subprocess.run",
        lambda *args, **kwargs: MissingPackage(),
    )

    with pytest.raises(RuntimeError) as error:
        _require_entrypoint_dependencies("display", "humble", {})

    message = str(error.value)
    assert "joint_state_publisher_gui" in message
    assert "ros-humble-joint-state-publisher-gui" in message
