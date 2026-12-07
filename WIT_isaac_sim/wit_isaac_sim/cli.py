from __future__ import annotations

import argparse
import os
from pathlib import Path
import subprocess

import numpy as np

from .registry import (
    DEFAULT_PRODUCT_ID,
    PACKAGE_ROOT,
    PRODUCT_IDS,
    load_product,
    validate_product,
)


def _find_runtime(explicit: str | None, explicit_python: str | None = None) -> Path:
    python_candidates: list[Path] = []
    if explicit_python:
        python_candidates.append(Path(explicit_python))
    if os.environ.get("ISAACSIM_PYTHON"):
        python_candidates.append(Path(os.environ["ISAACSIM_PYTHON"]))
    python_candidates.append(PACKAGE_ROOT / "env" / "bin" / "python")
    for candidate in python_candidates:
        if candidate.is_file():
            return candidate.resolve()
    candidates: list[Path] = []
    if explicit:
        candidates.append(Path(explicit))
    if os.environ.get("ISAACSIM_ROOT"):
        candidates.append(Path(os.environ["ISAACSIM_ROOT"]))
    candidates.extend(
        [
            PACKAGE_ROOT.parent / ".simulators" / "isaacsim-6.0",
            PACKAGE_ROOT / "isaacsim",
        ]
    )
    for candidate in candidates:
        if (candidate / "python.sh").is_file():
            return (candidate / "python.sh").resolve()
    searched = "\n  - ".join(str(path) for path in (*python_candidates, *candidates))
    raise FileNotFoundError(
        "未找到 Isaac Sim Python。设置 ISAACSIM_PYTHON/ISAACSIM_ROOT，"
        "或使用 --isaac-python/--isaac-root 指定。"
        f"\n已检查:\n  - {searched}"
    )


def _run(args: argparse.Namespace) -> int:
    python = _find_runtime(args.isaac_root, args.isaac_python)
    command = [
        str(python),
        "-m",
        "wit_isaac_sim.receiver",
        "--product",
        args.product,
    ]
    if args.headless:
        command.append("--headless")
    if args.mode is not None:
        command.extend(["--mode", args.mode])
    if args.max_frames is not None:
        command.extend(["--max-frames", str(args.max_frames)])
    if args.motor_bridge_port is not None:
        command.extend(["--motor-bridge-port", str(args.motor_bridge_port)])
    if args.dry_run:
        print("PYTHONPATH=" + str(PACKAGE_ROOT))
        print(" ".join(command))
        return 0
    environment = os.environ.copy()
    old_pythonpath = environment.get("PYTHONPATH")
    environment["PYTHONPATH"] = str(PACKAGE_ROOT) + (
        os.pathsep + old_pythonpath if old_pythonpath else ""
    )
    try:
        return subprocess.run(command, env=environment, check=False).returncode
    except KeyboardInterrupt:
        return 130


def _client(args: argparse.Namespace):
    from .control_client import IsaacUdpClient

    return IsaacUdpClient(load_product(args.product), timeout=args.timeout)


def _print_state(state) -> None:
    print("joint_positions:", " ".join(f"{value:.6f}" for value in state.joint_positions))
    if state.joint_velocities is not None:
        print("joint_velocities:", " ".join(f"{value:.6f}" for value in state.joint_velocities))
    print(f"gripper_position: {state.gripper_position:.6f}")
    print(f"simulation_time: {state.simulation_time:.6f}")


def _control(args: argparse.Namespace) -> int:
    spec = load_product(args.product)
    client = _client(args)
    try:
        if args.command == "state":
            _print_state(client.state())
            return 0
        if args.command == "move-joints":
            result = client.execute(
                np.asarray(args.positions), duration=args.duration, rate_hz=args.rate
            )
            _print_state(result)
            return 0
        if args.command == "joint-test":
            initial_state = client.state()
            home = np.asarray(initial_state.joint_positions)
            from .kinematics import SerialKinematics

            model = SerialKinematics(spec.urdf_path, spec.joint_names, spec.end_effector_frame)
            for index, name in enumerate(spec.joint_names):
                positive_room = model.upper[index] - home[index]
                negative_room = home[index] - model.lower[index]
                direction = 1.0 if positive_room >= negative_room else -1.0
                excursion = min(args.amplitude, 0.8 * max(positive_room, negative_room))
                target = home.copy()
                target[index] += direction * excursion
                print(f"[joint-test] {name}: {home[index]:.4f} -> {target[index]:.4f} -> home")
                client.execute(target, duration=args.duration, rate_hz=args.rate)
                client.execute(home, duration=args.duration, rate_hz=args.rate)
            if spec.gripper_max > 0:
                print(f"[joint-test] gripper: close -> {spec.gripper_max:.4f}m -> close")
                client.execute(home, duration=args.duration, rate_hz=args.rate, gripper=spec.gripper_max)
                client.execute(home, duration=args.duration, rate_hz=args.rate, gripper=0.0)
            _print_state(client.state())
            return 0
        if args.command in {"fk", "move-pose"}:
            from .kinematics import SerialKinematics, pose_from_xyz_rpy

            model = SerialKinematics(spec.urdf_path, spec.joint_names, spec.end_effector_frame)
            current = client.state()
            current_q = np.asarray(current.joint_positions)
            if args.command == "fk":
                transform = model.forward(current_q)
                np.set_printoptions(precision=7, suppress=True)
                print(transform)
                return 0
            target = pose_from_xyz_rpy(np.asarray(args.xyz), np.asarray(args.rpy))
            result = model.inverse(
                target,
                current_q,
                position_only=args.position_only,
                tolerance=args.ik_tolerance,
            )
            print(
                f"[ik] success={result.success} error={result.error:.6g} "
                f"iterations={result.iterations}"
            )
            if not result.success:
                return 2
            final_state = client.execute(
                result.positions, duration=args.duration, rate_hz=args.rate
            )
            _print_state(final_state)
            return 0
    finally:
        client.close()
    return 1


def _add_client_options(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--product", choices=PRODUCT_IDS, default=DEFAULT_PRODUCT_ID)
    parser.add_argument("--timeout", type=float, default=1.0, help="状态反馈超时秒数")


def _add_motion_options(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--duration", type=float, help="轨迹时长；省略时按速度上限计算")
    parser.add_argument("--rate", type=float, default=100.0, help="命令流频率 Hz")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="WIT Isaac Sim 统一入口")
    subparsers = parser.add_subparsers(dest="command", required=True)
    subparsers.add_parser("list", help="列出支持的机械臂电机版本")
    subparsers.add_parser("validate", help="验证配置、USD 和共享资源")
    run = subparsers.add_parser("run", help="启动指定机械臂的共享 Isaac Sim 场景")
    run.add_argument(
        "--product",
        choices=PRODUCT_IDS,
        default=DEFAULT_PRODUCT_ID,
        help=f"机械臂产品（默认 {DEFAULT_PRODUCT_ID}，Wit_Rebot_HT）",
    )
    run.add_argument("--isaac-root", help="Isaac Sim 安装目录")
    run.add_argument("--isaac-python", help="Isaac Sim pip/Conda 环境的 Python")
    run.add_argument("--headless", action="store_true")
    run.add_argument(
        "--mode", choices=("physics", "mirror"), help="覆盖配置中的物理驱动/直接镜像模式"
    )
    run.add_argument("--max-frames", type=int, help="测试时限制运行帧数；默认持续运行")
    run.add_argument("--motor-bridge-port", type=int, help="覆盖 witd 电机桥 TCP 端口")
    run.add_argument("--dry-run", action="store_true", help="只显示将执行的命令")
    state = subparsers.add_parser("state", help="读取 PhysX 测得的关节状态")
    _add_client_options(state)
    move_joints = subparsers.add_parser("move-joints", help="最小加加速度关节轨迹控制")
    _add_client_options(move_joints)
    _add_motion_options(move_joints)
    move_joints.add_argument("positions", type=float, nargs=6, metavar="Q")
    joint_test = subparsers.add_parser("joint-test", help="逐轴和夹爪联动测试")
    _add_client_options(joint_test)
    _add_motion_options(joint_test)
    joint_test.add_argument("--amplitude", type=float, default=0.15, help="单轴测试幅度 rad")
    fk = subparsers.add_parser("fk", help="用规范 URDF 计算当前末端位姿")
    _add_client_options(fk)
    move_pose = subparsers.add_parser("move-pose", help="逆运动学和关节轨迹控制")
    _add_client_options(move_pose)
    _add_motion_options(move_pose)
    move_pose.add_argument("xyz", type=float, nargs=3, metavar=("X", "Y", "Z"))
    move_pose.add_argument("--rpy", type=float, nargs=3, default=(0.0, 0.0, 0.0))
    move_pose.add_argument("--position-only", action="store_true")
    move_pose.add_argument("--ik-tolerance", type=float, default=1e-4)
    return parser


def main() -> None:
    args = build_parser().parse_args()
    if args.command == "list":
        for product_id in PRODUCT_IDS:
            spec = load_product(product_id)
            print(f"{product_id}\t{spec.display_name}\t{spec.asset_path.relative_to(PACKAGE_ROOT)}")
        return
    if args.command == "validate":
        failed = False
        for product_id in PRODUCT_IDS:
            spec = load_product(product_id)
            errors = validate_product(spec)
            if errors:
                failed = True
                print(f"[FAIL] {product_id} ({spec.display_name})")
                for error in errors:
                    print(f"  - {error}")
            else:
                print(f"[OK]   {product_id} ({spec.display_name})")
        raise SystemExit(1 if failed else 0)
    if args.command == "run":
        raise SystemExit(_run(args))
    raise SystemExit(_control(args))
