#!/usr/bin/env python3
"""正运动学仿真 — 交互式关节角度控制 + MeshCat 实时可视化。

用法:
    python WIT_visualization/wit_visualization/meshcat/fk_viewer.py

控制:
    输入 6 个机械臂关节角度（度），可附加第 7 个夹爪电机角度
    第 7 个值按 WIT 配置映射为左右夹指的直线位移
    例: 0 0 0 0 0 0
    例: 45 -30 -15 0 45 90
    例: 30 0 0 0 0 0 -180  # J7=-180°，夹爪部分张开
    z: 返回上一级菜单
    q / quit / exit: 退出当前仿真
"""

import sys
import signal
import time
from pathlib import Path

import numpy as np
import pinocchio as pin

PROJECT_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(PROJECT_ROOT / "WIT_pinocchio"))
sys.path.insert(0, str(PROJECT_ROOT / "WIT_visualization"))

from wit_pinocchio.kinematics import compute_fk, get_arm_joint_count
from wit_pinocchio.mapping import (
    gripper_motor_to_model_positions,
    motor_positions_to_model_q,
)
from wit_visualization.meshcat.visualizer import Visualizer

should_exit = False


def signal_handler(sig, frame):
    global should_exit
    should_exit = True
    print("\n退出.")


def main():
    signal.signal(signal.SIGINT, signal_handler)

    print("加载可视化器...")
    viz = Visualizer()
    n_arm = get_arm_joint_count(viz.model)
    has_model_gripper = viz.model.nq > n_arm
    q = pin.neutral(viz.model)
    viz.update(q)

    if has_model_gripper:
        print(f"MeshCat 已打开. 输入 {n_arm} 或 {n_arm + 1} 个角度（度）:")
        print(f"  前 {n_arm} 个控制 arm；可选第 7 个值控制夹爪电机")
    else:
        print(f"MeshCat 已打开. 输入 {n_arm} 个机械臂关节角（度）:")
        print("  当前运动学模型不包含夹爪运动自由度")
    print("  z: 返回上一级菜单")
    print("  q/quit/exit: 退出当前仿真\n")

    while not should_exit:
        time.sleep(0.01)

        try:
            line = input("关节角度 > ").split("#", 1)[0].strip().lower()
        except (EOFError, KeyboardInterrupt):
            break

        if line in ("z", "back"):
            print("返回上一级菜单.")
            break

        if line in ("q", "quit", "exit"):
            break

        if not line:
            continue

        try:
            q_deg = [float(x) for x in line.split()]
            valid_lengths = (n_arm, n_arm + 1) if has_model_gripper else (n_arm,)
            if len(q_deg) not in valid_lengths:
                requirement = (
                    f"{n_arm} 或 {n_arm + 1} 个值（最后一个是夹爪电机角度）"
                    if has_model_gripper
                    else f"{n_arm} 个机械臂关节角"
                )
                print(f"需要 {requirement}\n")
                continue
        except ValueError:
            print("无效输入\n")
            continue

        if not np.all(np.isfinite(q_deg)):
            print("输入必须是有限数字\n")
            continue
        try:
            q = motor_positions_to_model_q(np.radians(q_deg), model=viz.model)
        except ValueError as exc:
            print(f"超出模型或夹爪限位: {exc}\n")
            continue
        if len(q_deg) == n_arm + 1:
            fingers = gripper_motor_to_model_positions(np.radians(q_deg[-1]))
            print(
                f"  夹爪电机 {q_deg[-1]:g}° -> "
                f"left={fingers['finger_left'] * 1000:.2f} mm, "
                f"right={fingers['finger_right'] * 1000:.2f} mm"
            )
        viz.update(q)

        pos, rot, _ = compute_fk(viz.model, q)
        euler = np.degrees(pin.rpy.matrixToRpy(rot))
        print(f"  末端位置: [{pos[0]:+.4f}, {pos[1]:+.4f}, {pos[2]:+.4f}] m")
        print(f"  末端姿态: [{euler[0]:+.2f}, {euler[1]:+.2f}, {euler[2]:+.2f}] deg\n")


if __name__ == "__main__":
    main()
