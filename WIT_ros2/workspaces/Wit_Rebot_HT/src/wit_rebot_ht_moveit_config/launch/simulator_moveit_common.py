"""Shared ROS 2 launcher for WIT_SIMULATOR/1 physics backends."""

from __future__ import annotations

from datetime import datetime
import os
import sys
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


PRODUCT_ID = "wit_rebot_ht_v1"


def _boolean(value: str) -> bool:
    normalized = value.strip().lower()
    if normalized in {"1", "true", "yes", "on"}:
        return True
    if normalized in {"0", "false", "no", "off"}:
        return False
    raise ValueError(f"expected a boolean launch value, got {value!r}")


def _repository_root() -> Path:
    configured = os.environ.get("WIT_REBOT_ROOT")
    candidates = [Path(configured).expanduser()] if configured else []
    candidates.extend(Path(__file__).resolve().parents)
    for candidate in candidates:
        if (candidate / "configs/active.yaml").is_file():
            return candidate.resolve()
    raise RuntimeError("cannot locate WIT repository; set WIT_REBOT_ROOT")


def _simulator_command(root: Path, backend: str, host: str, port: int, headless: bool):
    if backend == "mujoco":
        python = root / "miniforge3/envs/wit-rebot/bin/python"
        if not python.is_file():
            raise FileNotFoundError(f"MuJoCo Python does not exist: {python}")
        return [
            "env",
            "-u",
            "LD_LIBRARY_PATH",
            f"PYTHONPATH={root / 'WIT_mujoco'}",
            str(python),
            "-m",
            "wit_mujoco",
            "serve",
            "--product",
            PRODUCT_ID,
            "--host",
            host,
            "--port",
            str(port),
            "--headless" if headless else "--viewer",
        ]
    if backend == "isaac":
        python = root / "WIT_isaac_sim/env/bin/python"
        if not python.is_file():
            raise FileNotFoundError(f"Isaac Sim Python does not exist: {python}")
        return [
            "env",
            "-u",
            "PYTHONPATH",
            "-u",
            "LD_LIBRARY_PATH",
            f"PYTHONPATH={root / 'WIT_isaac_sim'}",
            str(python),
            "-m",
            "wit_isaac_sim.receiver",
            "--product",
            PRODUCT_ID,
            "--mode",
            "physics",
            "--motor-bridge-port",
            str(port),
            *(["--headless"] if headless else []),
        ]
    raise ValueError(f"unsupported simulator backend {backend!r}")


def _launch_setup(context, *, backend: str, shadow: bool):
    root = _repository_root()
    host = "127.0.0.1"
    port = int(LaunchConfiguration("simulator_port").perform(context))
    runtime_port = int(LaunchConfiguration("runtime_port").perform(context))
    startup_timeout = float(LaunchConfiguration("startup_timeout").perform(context))
    headless = _boolean(LaunchConfiguration("headless").perform(context))
    if not 1 <= port <= 65535 or not 1 <= runtime_port <= 65535:
        raise ValueError("simulator_port and runtime_port must be in range 1..65535")
    if port == runtime_port:
        raise ValueError("simulator_port and runtime_port must be different")
    if startup_timeout <= 0.0:
        raise ValueError("startup_timeout must be positive")
    # This is a hard escape hatch, not a fixed delay.  The supervisor watches
    # ros2_control's persistent RPC connection and normally exits immediately
    # after safe-home closes it.  Fifty seconds matches the plugin's 45 s home
    # RPC timeout while still bounding a failed shutdown.
    shutdown_grace = 50.0

    sys.path.insert(0, str(root))
    from WIT_commissioning.common.witd_launcher import deployment_executable
    witd = deployment_executable("WIT_REBOT_HT_V1")
    if not witd.is_file():
        raise FileNotFoundError(
            f"witd does not exist: {witd}; run ./Wit_Rebot_setup.sh runtime first"
        )
    waiter = (
        Path(get_package_prefix("wit_runtime_ros2_control"))
        / "lib/wit_runtime_ros2_control/wait_for_simulator"
    )
    if not waiter.is_file():
        raise FileNotFoundError(f"simulator waiter is not installed: {waiter}")

    guard = (
        Path(get_package_prefix("wit_runtime_ros2_control"))
        / "lib/wit_runtime_ros2_control/guarded_simulator"
    )
    if not guard.is_file():
        raise FileNotFoundError(f"simulator process guard is not installed: {guard}")
    simulator = ExecuteProcess(
        cmd=[
            str(guard),
            "--runtime-host",
            host,
            "--runtime-port",
            str(runtime_port),
            "--shutdown-grace",
            str(shutdown_grace),
            "--",
            *_simulator_command(root, backend, host, port, headless),
        ],
        cwd=str(root),
        output="screen",
        sigterm_timeout=str(shutdown_grace + 5.0),
    )
    witd_command = [
        str(witd),
        "--serve",
        "--rpc-port",
        str(runtime_port),
        "--rate-hz",
        "200",
    ]
    endpoint = f"{backend}@{host}:{port}"
    if shadow:
        configured_log = LaunchConfiguration("shadow_log").perform(context).strip()
        log = Path(configured_log).expanduser() if configured_log else (
            root
            / "logs/witd/wit_rebot_ht"
            / f"ros2_{backend}_shadow_{datetime.now():%Y%m%d_%H%M%S}.csv"
        )
        if not log.is_absolute():
            log = root / log
        witd_command.extend(["--shadow-simulator", endpoint, "--shadow-log", str(log)])
        print(f"ROS2 real/{backend} shadow comparison CSV: {log}", flush=True)
    else:
        witd_command.extend(["--simulator", endpoint])

    runtime_command = [
        str(waiter),
        "--host",
        host,
        "--port",
        str(port),
        "--timeout",
        str(startup_timeout),
        "--shutdown-grace",
        str(shutdown_grace),
        "--",
        *witd_command,
    ]

    runtime = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory("wit_rebot_ht_moveit_config")
            + "/launch/witd_moveit.launch.py"
        ),
        launch_arguments={
            "use_rviz": LaunchConfiguration("use_rviz"),
            "runtime_backend": "hardware" if shadow else backend,
            "runtime_port": str(runtime_port),
            "runtime_wait_timeout": str(startup_timeout),
            "controller_config": "runtime_ros2_controllers_gazebo.yaml",
            "velocity_limit": LaunchConfiguration("velocity_limit"),
            "gripper_velocity_limit": LaunchConfiguration("gripper_velocity_limit"),
            "safe_home_velocity_limit": LaunchConfiguration(
                "safe_home_velocity_limit"
            ),
        }.items(),
    )
    wait_then_witd = ExecuteProcess(
        cmd=runtime_command,
        cwd=str(root),
        output="screen",
        sigterm_timeout=str(shutdown_grace + 5.0),
    )
    monitor = Node(
        package="wit_runtime_ros2_control",
        executable="simulator_state_publisher",
        output="screen",
        parameters=[
            {
                "host": host,
                "port": port,
                "product_id": PRODUCT_ID,
                "backend_name": backend + ("_shadow" if shadow else ""),
                "poll_rate_hz": 50.0,
            }
        ],
    )
    return [
        simulator,
        RegisterEventHandler(
            OnProcessExit(
                target_action=simulator,
                on_exit=[Shutdown(reason=f"{backend} simulator exited")],
            )
        ),
        wait_then_witd,
        RegisterEventHandler(
            OnProcessExit(
                target_action=wait_then_witd,
                on_exit=[Shutdown(reason="witd simulator session exited")],
            )
        ),
        monitor,
        TimerAction(period=1.0, actions=[runtime]),
    ]


def generate_simulator_launch(*, backend: str, shadow: bool = False) -> LaunchDescription:
    default_port = "9765" if backend == "mujoco" else "9767"
    default_timeout = "60.0" if backend == "mujoco" else "300.0"
    default_headless = "false"
    actions = [
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument("headless", default_value=default_headless),
        DeclareLaunchArgument("simulator_port", default_value=default_port),
        DeclareLaunchArgument("runtime_port", default_value="8765"),
        DeclareLaunchArgument("startup_timeout", default_value=default_timeout),
        DeclareLaunchArgument("velocity_limit", default_value="0.5"),
        DeclareLaunchArgument("gripper_velocity_limit", default_value="1.0"),
        DeclareLaunchArgument("safe_home_velocity_limit", default_value="0.3"),
    ]
    if shadow:
        actions.append(DeclareLaunchArgument("shadow_log", default_value=""))
    actions.append(
        OpaqueFunction(
            function=lambda context: _launch_setup(
                context, backend=backend, shadow=shadow
            )
        )
    )
    return LaunchDescription(actions)
