#!/usr/bin/env python3
"""WIT ROS2 single user entry point.

The selected robot comes from configs/active.yaml. ROS and colcon environments
are loaded by wit_ros2.cli, so users do not need to source setup files first.
"""

from __future__ import annotations

import argparse
import fcntl
import os
from pathlib import Path
import shlex
import subprocess
import sys


PACKAGE_ROOT = Path(__file__).resolve().parent
REPOSITORY_ROOT = PACKAGE_ROOT.parent
PROJECT_PYTHON = REPOSITORY_ROOT / "miniforge3" / "envs" / "wit-rebot" / "bin" / "python"

# Make the documented command work from base/system Python as well. ROS2 nodes
# still use the system Python selected by their own shebangs; this re-exec only
# provides PyYAML and the repository management CLI.
if (
    PROJECT_PYTHON.is_file()
    and Path(sys.executable).resolve() != PROJECT_PYTHON.resolve()
    and os.environ.get("WIT_ROS2_BOOTSTRAPPED") != "1"
):
    environment = dict(os.environ)
    environment["WIT_ROS2_BOOTSTRAPPED"] = "1"
    os.execve(str(PROJECT_PYTHON), [str(PROJECT_PYTHON), __file__, *sys.argv[1:]], environment)

if str(REPOSITORY_ROOT) not in sys.path:
    sys.path.insert(0, str(REPOSITORY_ROOT))

from WIT_ros2.wit_ros2.cli import main as cli_main  # noqa: E402
from WIT_ros2.wit_ros2.registry import active_product_id, load_product  # noqa: E402


ENTRYPOINTS = (
    "display",
    "moveit",
    "runtime",
    "gravity",
    "mit",
    "posvel",
    "gazebo",
    "mujoco",
    "mujoco-twin",
    "isaac",
)


def acquire_product_lock(product_id: str):
    """Hold one foreground ROS task per selected robot product."""
    lock_root = Path(os.environ.get("XDG_RUNTIME_DIR") or "/tmp")
    lock_path = lock_root / f"wit_ros2_{product_id}.lock"
    lock_file = lock_path.open("w", encoding="utf-8")
    try:
        fcntl.flock(lock_file.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError as exc:
        lock_file.close()
        raise RuntimeError(
            f"{product_id} 已有启动实例，请等待旧会话退出"
        ) from exc
    return lock_file


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="WIT ROS2统一入口；机器人型号自动读取 configs/active.yaml"
    )
    parser.add_argument("--drawing", "--heart", dest="drawing", action="store_true", help="HT runtime 使用绘图独立关节限速")
    parser.add_argument(
        "command",
        choices=("doctor", "list", "validate", "build", "test", "monitor", "record-tracking", "demo", *ENTRYPOINTS),
        help="demo：运行指定应用示例；monitor：独立查看电机反馈",
    )
    parser.add_argument(
        "mode",
        nargs="?",
        choices=("menu", "free", "damped", "velocity_lock"),
        help="gravity模式；省略时显示三模式菜单",
    )
    csv_options = parser.add_mutually_exclusive_group()
    csv_options.add_argument(
        "--csv", dest="csv_mode", action="store_const", const="true",
        help="重力补偿直接开启 CSV 记录",
    )
    csv_options.add_argument(
        "--no-csv", dest="csv_mode", action="store_const", const="false",
        help="重力补偿直接关闭 CSV 记录",
    )
    parser.add_argument(
        "--headless",
        action="store_true",
        help="Gazebo、MuJoCo或Isaac不打开仿真/RViz图形窗口",
    )
    parser.add_argument(
        "--target",
        choices=("all", "ros2", "mujoco", "gazebo", "isaac"),
        default="all",
        help="doctor 要检查的环境（默认 all）",
    )
    return parser


def run_demo(arguments: list[str]) -> int:
    from WIT_commissioning.common.moveit_demo import DEMOS, active_demo_product, demo_script

    try:
        product = active_demo_product()
        if not arguments or arguments[0] in {"--help", "-h", "--list"}:
            print(f"用法：python WIT_ros2/run.py demo <程序名> [ROS 参数]\n{product.display_name}")
            demos = DEMOS.get(product.product_id, {})
            if not demos:
                print("可使用通用调试入口 monitor、gravity、mit 或 posvel。")
            for name, (_, description) in demos.items():
                print(f"  {name:34s} {description}")
            return 0
        name = demo_script(product.product_id, arguments[0]).stem
    except (KeyError, OSError, ValueError, RuntimeError) as error:
        print(error, file=sys.stderr)
        return 1
    cli_args = [
        "run", "--product", product.product_id, "--entrypoint", "demo",
        "--launch-arg", f"name:={name}",
    ]
    if len(arguments) > 1:
        cli_args.extend(["--launch-arg", f"ros_args:={shlex.join(arguments[1:])}"])
    return cli_main(cli_args)


def main(argv: list[str] | None = None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    # Monitoring can run alongside the active ROS task with its own terminal.
    if argv and argv[0] == "monitor":
        monitor = REPOSITORY_ROOT / "WIT_commissioning/demos/00_Wit_rebot_get_state.py"
        os.execv(sys.executable, [sys.executable, str(monitor), *argv[1:]])
    if argv and argv[0] == "demo":
        return run_demo(argv[1:])
    if argv and argv[0] == "record-tracking":
        from WIT_ros2.wit_ros2.cli import workspace_environment

        product = load_product(active_product_id())
        try:
            return subprocess.run([
                "/usr/bin/python3", str(PACKAGE_ROOT / "wit_ros2/Wit_Rebot_record_tracking.py"), *argv[1:]
            ], env=workspace_environment(product)).returncode
        except KeyboardInterrupt:
            return 130

    parser = build_parser()
    args = parser.parse_args(argv)
    if args.drawing and args.command != "runtime":
        parser.error("--drawing 仅用于 runtime")
    if args.mode is not None and args.command != "gravity":
        parser.error("只有 gravity 命令可以指定重力模式")
    if args.csv_mode is not None and args.command != "gravity":
        parser.error("--csv / --no-csv 仅用于 gravity；实机运动学自动记录")
    if args.headless and args.command not in {"gazebo", "mujoco", "mujoco-twin", "isaac"}:
        parser.error("--headless 仅用于 gazebo、mujoco、mujoco-twin 或 isaac")
    if args.target != "all" and args.command != "doctor":
        parser.error("--target 仅用于 doctor")
    if args.command == "doctor":
        from WIT_ros2.wit_ros2.doctor import run_doctor

        return run_doctor(REPOSITORY_ROOT, args.target)
    if args.command == "list":
        return cli_main(["list"])

    product_id = active_product_id()
    product = load_product(product_id)
    print(
        f"活动机器人：{product.display_name} "
        f"({product.config_product}, 来自 configs/active.yaml)",
        flush=True,
    )

    if args.command in {"validate", "build", "test"}:
        return cli_main([args.command, "--product", product_id])

    entrypoint = "kinematics" if args.command in {"mit", "posvel"} else args.command
    if entrypoint == "mujoco-twin":
        entrypoint = "mujoco_twin"
    cli_args = [
        "run", "--product", product_id, "--entrypoint", entrypoint,
    ]
    if args.drawing:
        if product_id != "wit_rebot_ht_v1":
            parser.error("--drawing 仅支持 HT")
        from WIT_commissioning.common.moveit_demo import drawing_settings
        try:
            speed = drawing_settings()["joint_velocity_rad_s"]
        except (KeyError, OSError, TypeError, ValueError) as error:
            parser.error(f"绘图配置不可用，{error}")
        cli_args.extend(["--launch-arg", f"velocity_limit:={speed}"])
    if args.command == "gravity":
        cli_args.extend(["--launch-arg", f"mode:={args.mode or 'menu'}"])
        if args.csv_mode is not None:
            cli_args.extend(["--launch-arg", f"csv:={args.csv_mode}"])
    elif args.command in {"mit", "posvel"}:
        cli_args.extend(["--launch-arg", f"mode:={args.command}"])
    elif args.command in {"gazebo", "mujoco", "mujoco-twin", "isaac"} and args.headless:
        cli_args.extend(["--launch-arg", "use_rviz:=false"])
        if args.command == "gazebo":
            cli_args.extend(["--launch-arg", "server_only:=-s"])
        else:
            cli_args.extend(["--launch-arg", "headless:=true"])
    if args.command == "mujoco-twin":
        print(
            "注意：mujoco-twin 使用真实机械臂作为主反馈并会使能实机；"
            "MuJoCo仅用于影子对照。请托住机械臂并清空工作区。",
            flush=True,
        )
    try:
        lock_file = acquire_product_lock(product_id)
    except RuntimeError as error:
        print(error, file=sys.stderr)
        return 1
    try:
        return cli_main(cli_args)
    finally:
        lock_file.close()


if __name__ == "__main__":
    raise SystemExit(main())
