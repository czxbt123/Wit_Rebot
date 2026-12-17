"""Shared ROS environment and trajectory ownership for individual MoveIt demos."""

from __future__ import annotations

import fcntl
import math
import mmap
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
PROJECT_PYTHON = ROOT / "miniforge3/envs/wit-rebot/bin/python"

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from WIT_ros2.wit_ros2.registry import ProductSpec


DEMO_DIRECTORY = ROOT / "WIT_commissioning/demos/Wit_Rebot_HT"
DRAWING_TARGETS = {"14_run_draw_heart", "15_run_draw_text"}
DRAWING_MODES = {"--preview": "preview", "--sim": "simulation", "--real": "real"}
GRASP_DEMOS = {
    "14_Wit_rebot_pick_banana": ("pick_banana", "活动相机识别与夹取香蕉"),
    "16_Wit_rebot_pick_banana_to_box": ("pick_banana_to_box", "抓取香蕉并放入盒子"),
    "17_Wit_rebot_graspnet_pick_banana": ("graspnet_pick_banana", "GraspNet 夹取香蕉"),
    "18_Wit_rebot_graspnet_pick_banana_to_box": (
        "graspnet_pick_banana_to_box", "GraspNet 抓取香蕉并放入盒子"
    ),
}
DEMOS = {
    "wit_rebot_ht_v1": {
        "10_Wit_rebot_cartesian_sine": ("11_run_cartesian_sine_trajectory", "笛卡尔正弦"),
        "12_Wit_rebot_draw_heart": ("14_run_draw_heart", "绘制爱心"),
        "13_Wit_rebot_draw_text": ("15_run_draw_text", "绘制英文或 SVG 轮廓"),
        **GRASP_DEMOS,
    },
}


def active_demo_product() -> ProductSpec:
    from WIT_ros2.wit_ros2.registry import active_product_id, load_product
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


def drawing_settings() -> dict[str, float]:
    """Read the active commissioning file once per launch, independent of grasp tuning."""
    import yaml
    try:
        active = yaml.safe_load((ROOT / "configs/active.yaml").read_text(encoding="utf-8"))
        config = ROOT / active["commissioning"]
        raw = yaml.safe_load(config.read_text(encoding="utf-8"))["drawing"]
    except (KeyError, TypeError, yaml.YAMLError) as exc:
        raise ValueError("请检查 configs/active.yaml 的 commissioning 路径与绘图配置 drawing") from exc
    if not isinstance(raw, dict):
        raise ValueError(f"{config} 的 drawing 应为参数映射")
    values = {}
    for key in ("joint_velocity_rad_s", "drawing_speed_m_s", "lift_speed_m_s",
                "corner_acceleration_m_s2", "trace_error_m"):
        value = raw.get(key)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"无效绘图参数 drawing.{key}")
        values[key] = float(value)
    return values


def drawing_arguments(arguments: list[str]) -> list[str]:
    """Choose one mode before ROS arguments. Do not allow a second path to real motion."""
    mode = "preview"
    if arguments and arguments[0] in DRAWING_MODES:
        mode = DRAWING_MODES[arguments[0]]
        arguments = arguments[1:]
    if arguments and arguments[0] != "--ros-args":
        raise ValueError("绘图模式只能在 --ros-args 前指定一次，支持 --preview、--sim 或 --real")
    options = arguments[1:]
    if len(options) % 2:
        raise ValueError("绘图参数请使用 --ros-args -p 参数名:=值")
    for flag, value in zip(options[::2], options[1::2]):
        if flag == "--log-level" and not value.startswith("-"):
            continue
        key, sep, _ = value.partition(":=")
        if flag not in ("-p", "--param") or not sep or not key.isidentifier():
            raise ValueError("仅支持 --ros-args -p 参数名:=值 和 --log-level 级别")
        if key in {"drawing_mode", "direct_ht"}:
            raise ValueError("请用 --preview、--sim 或 --real 选择模式，禁止覆盖执行模式")
    return ["--ros-args", "-p", f"drawing_mode:={mode}", *options]


def check_drawing_executable(executable: Path) -> None:
    # V1 understood preview vs. execution but drew without checking the gripper.
    try:
        with executable.open("rb") as binary, mmap.mmap(
            binary.fileno(), 0, access=mmap.ACCESS_READ
        ) as image:
            if image.find(b"WIT_DRAWING_MODE_V2") >= 0:
                return
    except (OSError, ValueError):
        pass
    raise RuntimeError("无法确认绘图程序支持闭爪和执行模式，请先运行 python WIT_ros2/run.py build")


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
    if target in DRAWING_TARGETS:
        check_drawing_executable(executable)
    return [str(executable), *ros_args]


def run_demo(product_id: str, script: str) -> int:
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
    from WIT_ros2.wit_ros2.cli import workspace_environment
    name = Path(script).stem
    target, description = DEMOS[product_id][name]
    ros_args = sys.argv[1:]
    if ros_args in (["-h"], ["--help"]):
        modes = "[--preview | --sim | --real] " if target in DRAWING_TARGETS else ""
        print(f"{name} · {description}\npython {Path(script).name} {modes}[--ros-args ...]")
        if target in DRAWING_TARGETS:
            print("在 --ros-args 前选择一种绘图模式")
            print("--preview  仅预演，不提交运动（默认）")
            print("--sim      在 MoveIt Mock 或 HT 纯仿真后端预演并确认执行")
            print("--real     在 HT runtime 下预演，按 Enter 使能执行，回零复核后失能")
            print("确认执行后先合上 J7 夹爪，再进场绘图。请预先清空夹爪间隙。")
            print("提示出现后输入 r 回车重播，q 回车取消。仅预演时 Enter 退出。")
            if target == "15_run_draw_text":
                print("英文或标志二选一，可省略参数后按提示输入英文")
                print("  --ros-args -p text:=WIT")
                print("  --ros-args -p svg_path:=WIT_tasks/drawing/wit_logo.svg")
        return 0

    try:
        product = active_demo_product()
        if product.product_id != product_id:
            raise RuntimeError(f"{name} 不适用于当前产品 {product.display_name}")
        if target in DRAWING_TARGETS:
            ros_args = drawing_arguments(ros_args)
            supplied = {arg.partition(":=")[0] for arg in ros_args[2::2]}
            for key, value in drawing_settings().items():
                if key != "joint_velocity_rad_s" and key not in supplied:
                    ros_args.extend(["-p", f"{key}:={value}"])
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
