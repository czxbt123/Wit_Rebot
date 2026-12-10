from __future__ import annotations

import subprocess
from pathlib import Path
from types import SimpleNamespace

import pytest

from WIT_ros2.wit_ros2.cli import (
    _require_entrypoint_dependencies,
    _restore_ros_pythonpath,
    _sanitize_ros_build_environment,
    build_parser,
    command_run,
    main,
)


def test_run_product_defaults_to_wit() -> None:
    args = build_parser().parse_args(["run", "--entrypoint", "moveit"])

    assert args.product == "wit_rebot_ht_v1"
    assert args.entrypoint == "moveit"


@pytest.mark.parametrize("command", ["validate", "build", "test"])
def test_noninteractive_commands_default_to_wit(command: str) -> None:
    args = build_parser().parse_args([command])

    assert args.product == "wit_rebot_ht_v1"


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


def test_run_ctrl_c_returns_shell_interrupt_status(monkeypatch) -> None:
    def interrupted(*_args, **_kwargs):
        raise KeyboardInterrupt

    monkeypatch.setattr("WIT_ros2.wit_ros2.cli.command_run", interrupted)

    assert main(["run", "--entrypoint", "moveit"]) == 130


def test_run_exports_the_selected_config_product(monkeypatch, tmp_path) -> None:
    product = SimpleNamespace(
        entrypoints={"gravity": ("ros2", "launch", "example", "gravity.launch.py")},
        workspace=tmp_path,
        ros_distro="humble",
        config_product="WIT_REBOT_HT_V1",
    )
    captured = {"environment": {}, "command": []}

    monkeypatch.setattr("WIT_ros2.wit_ros2.cli._require_valid", lambda _product: product)
    monkeypatch.setattr(
        "WIT_ros2.wit_ros2.cli.shutil.which",
        lambda _name, **_kwargs: "/usr/bin/ros2",
    )
    monkeypatch.setattr(
        "WIT_ros2.wit_ros2.cli._environment_from_setups", lambda _setups: {}
    )
    monkeypatch.setattr(
        "WIT_ros2.wit_ros2.cli._require_entrypoint_dependencies",
        lambda _entrypoint, _distro, environment: captured["environment"].update(environment),
    )
    waits = iter([KeyboardInterrupt(), 0])

    class MockLaunch:
        def __enter__(self):
            return self

        def __exit__(self, *_args):
            pass

        def wait(self):
            result = next(waits)
            if isinstance(result, KeyboardInterrupt):
                raise result
            return result

    def capture_launch(command, *_args, **_kwargs):
        captured["command"] = command
        return MockLaunch()

    monkeypatch.setattr(
        "WIT_ros2.wit_ros2.cli.subprocess.Popen",
        capture_launch,
    )

    assert command_run(
        "wit_rebot_ht_v1", "gravity", ["mode:=menu"]
    ) == 0
    assert captured["environment"]["WIT_EXPECTED_PRODUCT"] == "WIT_REBOT_HT_V1"
    assert (
        Path(captured["environment"]["WIT_REBOT_ROOT"])
        / "configs/active.yaml"
    ).is_file()
    assert captured["command"][-1] == "mode:=menu"
