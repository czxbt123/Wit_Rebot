"""ROS2 entry point for the existing WIT gravity-control task.

The launch file deliberately starts the commissioning adapter instead of
duplicating gravity equations in ROS2. witd remains the only hardware owner.
"""

import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def _repository_root() -> Path:
    configured = os.environ.get("WIT_REBOT_ROOT")
    if configured:
        root = Path(configured).expanduser().resolve()
        if (root / "WIT_commissioning").is_dir():
            return root
        raise RuntimeError(f"WIT_REBOT_ROOT 不包含 WIT_commissioning: {root}")
    for candidate in (Path.cwd().resolve(), *Path(__file__).resolve().parents):
        if (candidate / "WIT_commissioning" / "demos" / "01_Wit_rebot_gravity_compensation.py").is_file():
            return candidate
    raise RuntimeError("找不到仓库根目录；请设置 WIT_REBOT_ROOT")


def _python_executable(root: Path) -> Path:
    configured = os.environ.get("WIT_PYTHON_EXECUTABLE")
    candidates = []
    if configured:
        candidates.append(Path(configured).expanduser())
    candidates.extend(
        [
            root / "miniforge3" / "envs" / "wit-rebot" / "bin" / "python",
            root / "miniforge3" / "envs" / "wit-pinocchio" / "bin" / "python",
        ]
    )
    for candidate in candidates:
        if candidate.is_file():
            return candidate.resolve()
    raise RuntimeError(
        "找不到 WIT Python 环境；请设置 "
        "WIT_PYTHON_EXECUTABLE=/path/to/python"
    )


def _launch_setup(context):
    mode = LaunchConfiguration("mode").perform(context)
    motors = LaunchConfiguration("motors").perform(context)
    csv_enabled = LaunchConfiguration("csv").perform(context).lower()
    if mode not in {"menu", "free", "damped", "velocity_lock"}:
        raise RuntimeError(
            "mode 必须是 menu、free、damped 或 velocity_lock"
        )
    if csv_enabled not in {"ask", "true", "false"}:
        raise RuntimeError("csv 必须是 ask、true 或 false")
    root = _repository_root()
    command = [
        str(_python_executable(root)),
        str(root / "WIT_commissioning" / "demos" / "01_Wit_rebot_gravity_compensation.py"),
        "--mode", mode,
        "--motors", motors,
    ]
    # Without a flag, the commissioning console asks before enabling motors.
    if csv_enabled != "ask":
        command.append("--csv" if csv_enabled == "true" else "--no-csv")
    # Interactive prompts do not end in a newline. Sending stdout through the
    # launch logger would therefore hide the prompt until after the operator
    # presses Enter. Bind all three standard streams directly to the
    # controlling terminal so menus, confirmation, q and the controlled-exit
    # keyboard path behave the same as a direct Python invocation.
    terminal = os.ctermid()
    return [ExecuteProcess(
        cmd=[
            "bash", "-lc",
            f'exec < {terminal} > {terminal} 2>&1; exec "$@"',
            "wit-gravity-task", *command,
        ],
        cwd=str(root), output="screen",
        # Controlled return can take longer than ROS launch's default 5 s.
        sigterm_timeout="120")]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "mode", default_value="menu",
                description="menu | free | damped | velocity_lock"),
            DeclareLaunchArgument("motors", default_value="1,2,3,4,5,6"),
            DeclareLaunchArgument(
                "csv", default_value="ask",
                description="ask | true | false"),
            OpaqueFunction(function=_launch_setup),
        ]
    )
