"""ROS2 entry point for the existing Pinocchio kinematics console."""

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
        if (candidate / "WIT_commissioning" / "demos" / "02_Wit_rebot_kinematics.py").is_file():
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
    if mode not in {"fk", "ik", "posvel", "mit"}:
        raise RuntimeError("mode 必须是 fk、ik、posvel 或 mit")
    root = _repository_root()
    command = [
        str(_python_executable(root)),
        str(root / "WIT_commissioning" / "demos" / "02_Wit_rebot_kinematics.py"),
        "--mode", mode,
    ]
    # Keep prompts visible immediately instead of buffering non-newline input
    # prompts inside the ros2 launch logger.
    terminal = os.ctermid()
    return [ExecuteProcess(
        cmd=[
            "bash", "-lc",
            f'exec < {terminal} > {terminal} 2>&1; exec "$@"',
            "wit-kinematics-task", *command,
        ],
        cwd=str(root), output="screen",
        # Allow witd to finish a controlled return before launch escalates.
        sigterm_timeout="120")]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "mode", default_value="mit",
                description="fk | ik | posvel | mit"),
            OpaqueFunction(function=_launch_setup),
        ]
    )
