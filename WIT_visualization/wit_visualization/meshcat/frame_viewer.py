#!/usr/bin/env python3
"""显示 base_link、J1～J6 与 tcp_link 的 MeshCat 坐标轴。

红色 = +X，绿色 = +Y，蓝色 = +Z。程序只加载 URDF 并做正运动学，
不会访问串口、CAN 或使能电机。
"""

import argparse
import signal
import sys
import time
from pathlib import Path

import meshcat.geometry as mcg
import numpy as np
import pinocchio as pin


PROJECT_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(PROJECT_ROOT / "WIT_pinocchio"))
sys.path.insert(0, str(PROJECT_ROOT / "WIT_visualization"))

from wit_pinocchio.kinematics import get_arm_joint_count  # noqa: E402
from wit_pinocchio.mapping import (  # noqa: E402
    gripper_motor_to_model_positions,
    motor_positions_to_model_q,
)
from wit_visualization.meshcat.visualizer import Visualizer  # noqa: E402


ARM_JOINT_FRAMES = tuple(f"joint{index}" for index in range(1, 7))
DEFAULT_FRAMES = ("base_link", *ARM_JOINT_FRAMES, "tcp_link")
GRIPPER_FRAMES = ("finger_left", "finger_right")
should_exit = False


def signal_handler(_sig, _frame):
    global should_exit
    should_exit = True
    print("\n退出.")


def compute_frame_poses(
    model: pin.Model,
    q: np.ndarray,
    frame_names: tuple[str, ...] | list[str],
) -> dict[str, pin.SE3]:
    """计算指定帧相对模型根坐标系的位姿，供查看器和测试共用。"""
    q = np.asarray(q, dtype=float)
    if q.shape != (model.nq,):
        raise ValueError(f"q 必须为形状 ({model.nq},)，实际为 {q.shape}")
    data = model.createData()
    pin.framesForwardKinematics(model, data, q)
    poses: dict[str, pin.SE3] = {}
    for name in frame_names:
        frame_id = model.getFrameId(name)
        if frame_id >= model.nframes or model.frames[frame_id].name != name:
            raise ValueError(f"URDF 中不存在坐标系 {name!r}")
        poses[name] = data.oMf[frame_id].copy()
    return poses


def print_frame_poses(model: pin.Model, q: np.ndarray, frame_names) -> None:
    """以米、度打印坐标系相对 base_link 的位姿。"""
    poses = compute_frame_poses(model, q, frame_names)
    base_from_world = poses["base_link"].inverse()
    print("\n相对 base_link 的坐标系位姿:")
    for name in frame_names:
        base_from_frame = base_from_world * poses[name]
        xyz = base_from_frame.translation
        rpy_deg = np.degrees(pin.rpy.matrixToRpy(base_from_frame.rotation))
        print(
            f"  {name:9s} xyz=[{xyz[0]:+.5f}, {xyz[1]:+.5f}, {xyz[2]:+.5f}] m  "
            f"rpy=[{rpy_deg[0]:+.2f}, {rpy_deg[1]:+.2f}, {rpy_deg[2]:+.2f}] deg"
        )


def show_frame_axes(
    viz: Visualizer,
    q: np.ndarray,
    frame_names: tuple[str, ...] | list[str],
    axis_length: float,
) -> None:
    """在专用 MeshCat 节点中创建或更新指定帧的三色坐标轴。"""
    poses = compute_frame_poses(viz.model, q, frame_names)
    for name, pose in poses.items():
        node = viz.meshcat[f"coordinate_frames/{name}"]
        node.set_object(mcg.triad(scale=float(axis_length)))
        node.set_transform(pose.homogeneous)
        if name == "tcp_link":
            origin = viz.meshcat[f"coordinate_frame_origins/{name}"]
            origin.set_object(
                mcg.Sphere(max(0.0025, float(axis_length) * 0.10)),
                mcg.MeshLambertMaterial(color=0x00D9FF),
            )
            origin.set_transform(pose.homogeneous)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="在 MeshCat 中显示 base_link、J1～J6、tcp_link 坐标轴"
    )
    parser.add_argument(
        "--axis-length",
        type=float,
        default=0.08,
        help="坐标轴长度，单位米（默认 0.08）",
    )
    parser.add_argument(
        "--include-gripper",
        action="store_true",
        help="额外显示 J7 对应的 finger_left、finger_right 移动关节",
    )
    return parser.parse_args()


def main() -> None:
    global should_exit
    args = parse_args()
    if not np.isfinite(args.axis_length) or args.axis_length <= 0:
        raise SystemExit("--axis-length 必须是大于 0 的有限数")

    signal.signal(signal.SIGINT, signal_handler)
    print("加载机械臂和坐标系查看器...")
    viz = Visualizer()
    n_arm = get_arm_joint_count(viz.model)
    frame_names = (
        DEFAULT_FRAMES
        + (GRIPPER_FRAMES if args.include_gripper else ())
    )
    q = pin.neutral(viz.model)
    viz.update(q)
    show_frame_axes(viz, q, frame_names, axis_length=args.axis_length)

    print("坐标轴颜色: 红色=+X，绿色=+Y，蓝色=+Z")
    print("显示坐标系: base_link、joint1～joint6、tcp_link")
    print("末端原点标记: 青色=tcp_link")
    if args.include_gripper:
        print("夹爪坐标系: finger_left、finger_right")
    print(
        f"输入 {n_arm} 个机械臂关节角，或再加第 7 个夹爪电机角度（度）更新模型"
    )
    print("例如: 0 0 0 0 0 0")
    print("输入 q 退出。此工具仅做离线 FK，不连接硬件。")
    print_frame_poses(viz.model, q, frame_names)

    while not should_exit:
        time.sleep(0.01)
        try:
            line = input("\n关节角度 > ").split("#", 1)[0].strip().lower()
        except (EOFError, KeyboardInterrupt):
            break
        if line in ("q", "quit", "exit"):
            break
        if not line:
            continue
        try:
            q_deg = np.asarray([float(value) for value in line.split()])
        except ValueError:
            print("无效输入")
            continue
        if q_deg.shape not in ((n_arm,), (n_arm + 1,)) or not np.all(np.isfinite(q_deg)):
            print(f"请输入 {n_arm} 或 {n_arm + 1} 个有限角度值")
            continue
        try:
            q = motor_positions_to_model_q(np.radians(q_deg), model=viz.model)
        except ValueError as exc:
            print(f"超出模型限位: {exc}")
            continue
        if len(q_deg) == n_arm + 1:
            fingers = gripper_motor_to_model_positions(np.radians(q_deg[-1]))
            print(
                f"夹爪: left={fingers['finger_left'] * 1000:.2f} mm, "
                f"right={fingers['finger_right'] * 1000:.2f} mm"
            )
        viz.update(q)
        show_frame_axes(viz, q, frame_names, axis_length=args.axis_length)
        print_frame_poses(viz.model, q, frame_names)

    print("查看器已退出.")


if __name__ == "__main__":
    main()
