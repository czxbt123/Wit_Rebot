"""Preflight checks used by the public ROS2/simulation tutorial."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import shutil
import socket
import subprocess


@dataclass(frozen=True)
class Check:
    level: str
    name: str
    detail: str


def _command_exists(name: str) -> bool:
    return shutil.which(name) is not None


def _port_available(port: int) -> bool:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as connection:
        connection.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            connection.bind(("127.0.0.1", port))
        except OSError:
            return False
    return True


def _python_imports(python: Path, module: str) -> bool:
    if not python.is_file():
        return False
    return subprocess.run(
        [str(python), "-c", f"import {module}"],
        check=False,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    ).returncode == 0


def collect_checks(repository_root: Path, target: str = "all") -> tuple[Check, ...]:
    root = repository_root.resolve()
    checks: list[Check] = []

    def record(ok: bool, name: str, good: str, bad: str, *, optional: bool = False) -> None:
        checks.append(Check("OK" if ok else ("WARN" if optional else "FAIL"), name, good if ok else bad))

    active = root / "configs" / "active.yaml"
    record(active.is_file(), "活动配置", str(active), "缺少 configs/active.yaml")
    record(_command_exists("cmake"), "CMake", "已安装", "未找到 cmake")
    record(_command_exists("git"), "Git", "已安装", "未找到 git")

    project_python = root / "miniforge3" / "envs" / "wit-rebot" / "bin" / "python"
    record(
        project_python.is_file(),
        "项目 Python",
        str(project_python),
        "缺少 wit-rebot 环境；请先按教程创建环境",
    )

    camera_submodules = (
        root / "WIT_vision/camera/geminiproplus/vendor/OrbbecSDK/CMakeLists.txt",
        root / "WIT_vision/camera/geminiproplus/vendor/pyorbbecsdk/setup.py",
    )
    record(
        all(path.is_file() for path in camera_submodules),
        "相机 SDK 子模块",
        "OrbbecSDK 与 pyorbbecsdk 已检出",
        "未完整检出；运行 git submodule update --init --recursive",
        optional=True,
    )

    if target in {"all", "ros2", "gazebo", "mujoco", "isaac"}:
        ros_setup = Path("/opt/ros/humble/setup.bash")
        record(ros_setup.is_file(), "ROS 2 Humble", str(ros_setup), "未安装 /opt/ros/humble")
        record(_command_exists("colcon"), "colcon", "已安装", "未找到 colcon")
        common_setup = root / "WIT_ros2" / "workspaces" / "common" / "install" / "setup.bash"
        product_setup = root / "WIT_ros2" / "workspaces" / "Wit_Rebot_HT" / "install" / "setup.bash"
        simulation_setup = root / "WIT_gazebo" / "ros2_ws" / "install" / "setup.bash"
        built = common_setup.is_file() and product_setup.is_file() and simulation_setup.is_file()
        record(
            built,
            "ROS 2 工作区",
            "公共、产品和仿真工作区已构建",
            "工作区尚未完整构建；运行 python WIT_ros2/run.py build",
        )

    witd_candidates = tuple((root / "build").glob("*/WIT_runtime/witd"))
    record(
        bool(witd_candidates),
        "witd",
        str(witd_candidates[0]) if witd_candidates else "",
        "没有找到已构建的 witd；请先执行 C++ 构建",
    )

    if target in {"all", "mujoco"}:
        record(
            _python_imports(project_python, "mujoco"),
            "MuJoCo",
            "Python 模块可用",
            "wit-rebot 环境中无法导入 mujoco",
            optional=target == "all",
        )

    if target in {"all", "gazebo"}:
        gazebo_available = _command_exists("gz") or Path("/opt/ros/humble/share/ros_gz_sim").is_dir()
        record(
            gazebo_available,
            "Gazebo",
            "Gazebo/ros_gz 可用",
            "未找到 Gazebo 或 ros_gz_sim",
            optional=target == "all",
        )

    if target in {"all", "isaac"}:
        isaac_python = root / "WIT_isaac_sim" / "env" / "bin" / "python"
        record(
            isaac_python.is_file(),
            "Isaac Sim",
            str(isaac_python),
            "未找到 WIT_isaac_sim/env；未使用 Isaac 时可忽略",
            optional=target == "all",
        )

    for port in (8765, 9765, 9766, 9767):
        record(
            _port_available(port),
            f"端口 {port}",
            "可用",
            "已被占用；请关闭旧的 ROS2/witd/仿真进程",
        )
    return tuple(checks)


def run_doctor(repository_root: Path, target: str = "all") -> int:
    checks = collect_checks(repository_root, target)
    for check in checks:
        print(f"[{check.level:4s}] {check.name}: {check.detail}")
    failures = sum(check.level == "FAIL" for check in checks)
    warnings = sum(check.level == "WARN" for check in checks)
    print(f"\n结果：{len(checks) - failures - warnings} 通过，{warnings} 警告，{failures} 失败")
    return 1 if failures else 0
