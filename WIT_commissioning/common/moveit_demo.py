"""Shared ROS environment and trajectory ownership for individual MoveIt demos."""

from __future__ import annotations

import fcntl
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
PROJECT_PYTHON = ROOT / "miniforge3/envs/wit-rebot/bin/python"

# Keep the short documented commands usable from a base/system shell.  These
# wrappers need PyYAML to resolve the active product before they exec the ROS2
# binary, but users should not have to activate Conda manually.
if (
    PROJECT_PYTHON.is_file()
    and Path(sys.executable).resolve() != PROJECT_PYTHON.resolve()
    and os.environ.get("WIT_MOVEIT_DEMO_BOOTSTRAPPED") != "1"
):
    environment = dict(os.environ)
    environment["WIT_MOVEIT_DEMO_BOOTSTRAPPED"] = "1"
    os.execve(
        str(PROJECT_PYTHON),
        [str(PROJECT_PYTHON), sys.argv[0], *sys.argv[1:]],
        environment,
    )

from WIT_ros2.wit_ros2.cli import workspace_environment  # noqa: E402
from WIT_ros2.wit_ros2.registry import (  # noqa: E402
    ProductSpec,
    active_product_id,
    load_product,
)


DEMO_DIRECTORY = ROOT / "WIT_commissioning/demos/Wit_Rebot_HT"
DEMOS = {
    "wit_rebot_ht_v1": {
        "10_Wit_rebot_cartesian_sine": ("11_run_cartesian_sine_trajectory", "笛卡尔正弦"),
        "12_Wit_rebot_draw_heart": ("14_run_draw_heart", "绘制爱心"),
        "13_Wit_rebot_draw_text": ("15_run_draw_text", "绘制文字"),
        "14_Wit_rebot_pick_banana": ("pick_banana", "Gemini Pro Plus 识别与夹取香蕉"),
        "16_Wit_rebot_pick_banana_to_box": (
            "pick_banana_to_box", "Gemini Pro Plus 抓取香蕉并放入盒子"
        ),
    },
}


def active_demo_product() -> ProductSpec:
    product = load_product(active_product_id())
    expected = os.environ.get("WIT_EXPECTED_PRODUCT")
    if expected and expected != product.config_product:
        raise RuntimeError(f"ROS2 产品 {expected} 与活动配置 {product.config_product} 不一致")
    return product


def demo_script(product_id: str, name: str) -> Path:
    demos = DEMOS.get(product_id, {})
    name = Path(name).stem if name.endswith(".py") else name
    if name not in demos:
        name = next((
            program for program, (target, _) in demos.items()
            if name in (target, program.replace("_Wit_rebot_", "_", 1))
        ), "")
    if not name:
        raise ValueError("当前产品没有该 Demo，请用 python WIT_ros2/run.py demo --list 查看")
    return DEMO_DIRECTORY / f"{name}.py"


def demo_command(
    target: str, ros_args: list[str], environment: dict[str, str]
) -> list[str]:
    package = "wit_rebot_ht_moveit_commander"
    prefix = subprocess.run(
        ["ros2", "pkg", "prefix", package],
        env=environment, capture_output=True, text=True, check=False,
    )
    executable = Path(prefix.stdout.strip()) / "lib" / package / target
    if prefix.returncode or not executable.is_file() or not os.access(executable, os.X_OK):
        raise RuntimeError(f"未找到 {target}，请先运行 python WIT_ros2/run.py build")
    return [str(executable), *ros_args]


def run_demo(product_id: str, script: str) -> int:
    name = Path(script).stem
    target, description = DEMOS[product_id][name]
    ros_args = sys.argv[1:]
    if ros_args in (["-h"], ["--help"]):
        print(f"{name} · {description}\n用法：python {Path(script).name} [--ros-args ...]")
        return 0

    try:
        product = active_demo_product()
        if product.product_id != product_id:
            raise RuntimeError(f"{name} 不适用于当前产品 {product.display_name}")
        environment = workspace_environment(product)
        # MoveIt 服务可以并行运行，同一产品的 Demo 依次发送轨迹。
        lock_root = Path(os.environ.get("XDG_RUNTIME_DIR") or "/tmp")
        lock_path = lock_root / f"wit_demo_{os.getuid()}_{product_id}.lock"
        with lock_path.open("a") as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as error:
                raise RuntimeError("已有 Demo 在运行，请先结束上一项") from error
            nodes = subprocess.run(
                ["ros2", "node", "list"], env=environment,
                capture_output=True, text=True, check=False, timeout=10,
            )
            if nodes.returncode or "/move_group" not in nodes.stdout.split():
                raise RuntimeError(
                    "未找到 MoveIt，请先在另一终端使用 python WIT_ros2/run.py moveit"
                )
            command = demo_command(target, ros_args, environment)
            # 保留锁，直接让 Demo 进程接收终端信号。
            os.set_inheritable(lock.fileno(), True)
            os.chdir(ROOT)
            os.execvpe(command[0], command, environment)
    except KeyboardInterrupt:
        return 130
    except (KeyError, OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
        print(f"{name} 启动失败：{error}", file=sys.stderr)
        return 1
    raise AssertionError("Demo 进程未启动")
