#!/usr/bin/env python3
"""WIT FK/IK POS_VEL commissioning check.

This is deliberately a kinematic actuator simulation, not a rigid-body
physics simulator.  It mirrors the first real-arm acceptance test:

* WIT URDF and six arm joints
* orientation-preserving world-XYZ IK target
* quintic minimum-jerk joint command
* per-joint POS_VEL slew-rate limit
* outbound, settle, return, settle

MeshCat is optional so the numerical path can run in CI/headless terminals.
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import pinocchio as pin


PROJECT_ROOT = Path(__file__).resolve().parents[2]
PINOCCHIO_ROOT = PROJECT_ROOT / "WIT_pinocchio"
VISUALIZATION_ROOT = PROJECT_ROOT / "WIT_visualization"
URDF_PATH = PROJECT_ROOT / "WIT_description/urdf/ReBot_Arm_WIT.urdf"
if str(PINOCCHIO_ROOT) not in sys.path:
    sys.path.insert(0, str(PINOCCHIO_ROOT))
if str(VISUALIZATION_ROOT) not in sys.path:
    sys.path.insert(0, str(VISUALIZATION_ROOT))

from wit_pinocchio.kinematics.inverse_kinematics import (  # noqa: E402
    IKSolverParams,
    solve_ik,
)


ARM_AXES = 6
END_FRAME = "end_link"
DEFAULT_START = np.array([0.0, -0.5, -1.0, 0.0, 0.0, 0.0])


@dataclass(frozen=True)
class SimulationConfig:
    rate_hz: float
    delta_xyz_m: np.ndarray
    move_duration_s: float
    settle_s: float
    velocity_limit_rad_s: float
    max_joint_step_rad: float
    start_arm_rad: np.ndarray
    joint_target_rad: np.ndarray | None
    joint_delta_rad: np.ndarray | None
    target_xyz_m: np.ndarray | None
    target_rpy_rad: np.ndarray | None


@dataclass(frozen=True)
class SimulationPlan:
    target_kind: str
    q_start: np.ndarray
    q_target: np.ndarray
    start_translation: np.ndarray
    target_translation: np.ndarray
    target_rotation: np.ndarray
    ik_iterations: int
    ik_error: float


@dataclass(frozen=True)
class SimulationResult:
    csv_path: Path
    samples: int
    max_joint_tracking_error_rad: float
    max_joint_speed_rad_s: float
    target_position_error_m: float
    target_orientation_error_rad: float
    return_joint_error_rad: float
    return_position_error_m: float


def _n_floats(text: str, count: int, label: str) -> np.ndarray:
    try:
        values = np.asarray([float(item) for item in text.split(",")])
    except ValueError as exc:
        raise argparse.ArgumentTypeError(
            f"{label}需要{count}个逗号分隔的数字",
        ) from exc
    if values.shape != (count,) or not np.all(np.isfinite(values)):
        raise argparse.ArgumentTypeError(f"{label}需要{count}个有限数值")
    return values


def _six_floats(text: str) -> np.ndarray:
    return _n_floats(text, ARM_AXES, "关节参数")


def _positive_float(text: str) -> float:
    value = float(text)
    if not math.isfinite(value) or value <= 0.0:
        raise argparse.ArgumentTypeError("必须是有限正数")
    return value


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="WIT 机械臂 200 Hz FK/IK POS_VEL 无硬件验收",
    )
    parser.add_argument("--rate-hz", type=_positive_float, default=200.0)
    parser.add_argument("--dx", type=float, default=0.005)
    parser.add_argument("--dy", type=float, default=0.0)
    parser.add_argument("--dz", type=float, default=0.0)
    parser.add_argument("--move-duration-s", type=_positive_float, default=3.0)
    parser.add_argument("--settle-s", type=_positive_float, default=1.0)
    parser.add_argument("--velocity-limit", type=_positive_float, default=0.05)
    parser.add_argument("--max-joint-step", type=_positive_float, default=0.08)
    parser.add_argument(
        "--start-joints",
        type=_six_floats,
        default=DEFAULT_START.copy(),
        metavar="J1,J2,J3,J4,J5,J6",
    )
    target_group = parser.add_mutually_exclusive_group()
    target_group.add_argument(
        "--joint-target",
        type=_six_floats,
        metavar="J1,J2,J3,J4,J5,J6",
    )
    target_group.add_argument(
        "--joint-delta",
        type=_six_floats,
        metavar="DJ1,DJ2,DJ3,DJ4,DJ5,DJ6",
    )
    target_group.add_argument(
        "--target-xyz",
        type=lambda value: _n_floats(value, 3, "target-xyz"),
        metavar="X,Y,Z",
    )
    parser.add_argument(
        "--target-rpy",
        type=lambda value: _n_floats(value, 3, "target-rpy"),
        metavar="ROLL,PITCH,YAW",
        help="绝对末端RPY（弧度）；可单独使用或与--target-xyz组合",
    )
    parser.add_argument(
        "--headless",
        action="store_true",
        help="不启动 MeshCat、不实时等待，用于快速数值验证",
    )
    parser.add_argument(
        "--log-dir",
        type=Path,
        default=PROJECT_ROOT / "logs/commissioning",
    )
    return parser.parse_args()


def validate_config(config: SimulationConfig) -> None:
    joint_mode = (
        config.joint_target_rad is not None
        or config.joint_delta_rad is not None
    )
    if joint_mode and config.target_rpy_rad is not None:
        raise ValueError("关节目标不能同时指定target-rpy")
    pose_mode = (
        config.target_xyz_m is not None
        or config.target_rpy_rad is not None
    )
    if not joint_mode and not pose_mode:
        delta_norm = float(np.linalg.norm(config.delta_xyz_m))
        if not 0.0 < delta_norm <= 0.020:
            raise ValueError("XYZ 偏移长度必须在 (0, 0.020] m")
    if not 1.0 <= config.rate_hz <= 1000.0:
        raise ValueError("rate-hz 必须在 [1, 1000]")
    if not 1.0 <= config.move_duration_s <= 30.0:
        raise ValueError("move-duration-s 必须在 [1, 30]")
    if not 0.2 <= config.settle_s <= 10.0:
        raise ValueError("settle-s 必须在 [0.2, 10]")
    if not 0.0 < config.velocity_limit_rad_s <= 0.20:
        raise ValueError("velocity-limit 必须在 (0, 0.20] rad/s")
    if not 0.0 < config.max_joint_step_rad <= 0.20:
        raise ValueError("max-joint-step 必须在 (0, 0.20] rad")


def frame_pose(
    model: pin.Model,
    data: pin.Data,
    frame_id: int,
    q: np.ndarray,
) -> pin.SE3:
    pin.framesForwardKinematics(model, data, q)
    return data.oMf[frame_id].copy()


def make_plan(model: pin.Model, config: SimulationConfig) -> SimulationPlan:
    if model.nq < ARM_AXES:
        raise ValueError("URDF 少于六个机械臂关节")
    frame_id = model.getFrameId(END_FRAME)
    if frame_id >= model.nframes:
        raise ValueError(f"URDF 没有末端坐标系 {END_FRAME!r}")

    q_start = pin.neutral(model)
    q_start[:ARM_AXES] = config.start_arm_rad
    lower = model.lowerPositionLimit[:ARM_AXES]
    upper = model.upperPositionLimit[:ARM_AXES]
    if np.any(config.start_arm_rad < lower) or np.any(config.start_arm_rad > upper):
        raise ValueError("仿真起始关节角超出 URDF 限位")

    data = model.createData()
    start_pose = frame_pose(model, data, frame_id, q_start)
    q_target = q_start.copy()
    if config.joint_target_rad is not None:
        target_kind = "absolute joint target"
        q_target[:ARM_AXES] = config.joint_target_rad
        target = frame_pose(model, data, frame_id, q_target)
        ik_iterations = 0
        ik_error = 0.0
    elif config.joint_delta_rad is not None:
        target_kind = "relative joint delta"
        q_target[:ARM_AXES] += config.joint_delta_rad
        target = frame_pose(model, data, frame_id, q_target)
        ik_iterations = 0
        ik_error = 0.0
    else:
        absolute_pose = (
            config.target_xyz_m is not None
            or config.target_rpy_rad is not None
        )
        target_kind = "absolute IK" if absolute_pose else "relative IK"
        target_translation = (
            config.target_xyz_m.copy()
            if config.target_xyz_m is not None
            else start_pose.translation.copy()
        )
        if not absolute_pose:
            target_translation += config.delta_xyz_m
        target_rotation = (
            pin.rpy.rpyToMatrix(*config.target_rpy_rad)
            if config.target_rpy_rad is not None
            else start_pose.rotation.copy()
        )
        target = pin.SE3(target_rotation, target_translation)
        translation_step = float(
            np.linalg.norm(target.translation - start_pose.translation),
        )
        rotation_step = float(
            np.linalg.norm(pin.log3(start_pose.rotation.T @ target.rotation)),
        )
        if (
            translation_step > 0.020
            or rotation_step > 0.20
            or (translation_step <= 1.0e-12 and rotation_step <= 1.0e-12)
        ):
            raise RuntimeError(
                "绝对IK要求非零小步：位置<=0.020m，姿态<=0.20rad",
            )
        ik = solve_ik(
            model,
            data,
            frame_id,
            target,
            q_start[:ARM_AXES],
            params=IKSolverParams(
                max_iter=500,
                tolerance=1.0e-4,
                damping=1.0e-6,
                step_size=0.5,
            ),
            controlled_joints=ARM_AXES,
            position_only=False,
        )
        if not ik.success:
            raise RuntimeError(
                f"IK 未收敛：iterations={ik.iterations}, error={ik.error:.6g}",
            )
        q_target[:ARM_AXES] = ik.q
        ik_iterations = ik.iterations
        ik_error = ik.error

    if np.any(q_target[:ARM_AXES] < lower) or np.any(q_target[:ARM_AXES] > upper):
        raise RuntimeError("目标关节角超出URDF限位")
    max_step = float(np.max(np.abs(q_target[:ARM_AXES] - q_start[:ARM_AXES])))
    if max_step > config.max_joint_step_rad:
        raise RuntimeError(
            f"最大关节变化 {max_step:.6f} rad 超过限制 "
            f"{config.max_joint_step_rad:.6f} rad",
        )
    peak_speed = 1.875 * max_step / config.move_duration_s
    if peak_speed > config.velocity_limit_rad_s + 1.0e-12:
        raise RuntimeError(
            f"五次轨迹峰值速度 {peak_speed:.6f} rad/s 超过POS_VEL限制 "
            f"{config.velocity_limit_rad_s:.6f} rad/s，请增加运动时间",
        )
    target_pose = frame_pose(model, data, frame_id, q_target)
    position_error = float(np.linalg.norm(target_pose.translation - target.translation))
    orientation_error = float(
        np.linalg.norm(pin.log3(target_pose.rotation.T @ target.rotation)),
    )
    if position_error > 0.0005 or orientation_error > 0.001:
        raise RuntimeError(
            "IK 的 FK 复核失败："
            f"position={position_error:.6g}m, orientation={orientation_error:.6g}rad",
        )
    return SimulationPlan(
        target_kind=target_kind,
        q_start=q_start,
        q_target=q_target,
        start_translation=start_pose.translation.copy(),
        target_translation=target.translation.copy(),
        target_rotation=target.rotation.copy(),
        ik_iterations=ik_iterations,
        ik_error=ik_error,
    )


def minimum_jerk(elapsed_s: float, duration_s: float) -> tuple[float, float]:
    s = float(np.clip(elapsed_s / duration_s, 0.0, 1.0))
    position = 10.0 * s**3 - 15.0 * s**4 + 6.0 * s**5
    velocity = (30.0 * s**2 - 60.0 * s**3 + 30.0 * s**4) / duration_s
    return position, velocity


def phase_command(
    source: np.ndarray,
    target: np.ndarray,
    elapsed_s: float,
    duration_s: float,
) -> tuple[np.ndarray, np.ndarray]:
    blend, blend_velocity = minimum_jerk(elapsed_s, duration_s)
    delta = target - source
    return source + blend * delta, blend_velocity * delta


def simulate(
    model: pin.Model,
    config: SimulationConfig,
    plan: SimulationPlan,
    *,
    visualizer=None,
    realtime: bool,
    log_dir: Path,
) -> SimulationResult:
    frame_id = model.getFrameId(END_FRAME)
    data = model.createData()
    dt = 1.0 / config.rate_hz
    phases = [
        ("startup_hold", plan.q_start, plan.q_start, 1.0),
        ("outbound", plan.q_start, plan.q_target, config.move_duration_s),
        ("target_settle", plan.q_target, plan.q_target, config.settle_s),
        ("return", plan.q_target, plan.q_start, config.move_duration_s),
        ("start_settle", plan.q_start, plan.q_start, config.settle_s),
    ]

    log_dir.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    csv_path = log_dir / f"posvel_kinematics_check_{stamp}.csv"
    q_actual = plan.q_start.copy()
    previous_actual = q_actual.copy()
    elapsed_total = 0.0
    samples = 0
    max_tracking_error = 0.0
    max_speed = 0.0
    target_actual_pose = None
    visited: list[np.ndarray] = []
    next_visual_time = 0.0
    wall_start = time.monotonic()

    fields = ["elapsed_s", "phase"]
    for joint in range(1, ARM_AXES + 1):
        fields.extend(
            [
                f"j{joint}_target_rad",
                f"j{joint}_actual_rad",
                f"j{joint}_velocity_rad_s",
            ],
        )
    fields.extend(["x_m", "y_m", "z_m"])

    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for phase, source, target, duration in phases:
            steps = max(1, int(round(duration * config.rate_hz)))
            for step in range(steps + 1):
                phase_elapsed = min(step * dt, duration)
                q_command, _ = phase_command(
                    source, target, phase_elapsed, duration,
                )
                # Emulate the motor's POS_VEL position target with a symmetric
                # per-joint speed cap.  No inertia/friction is fabricated here.
                maximum_step = config.velocity_limit_rad_s * dt
                q_actual[:ARM_AXES] += np.clip(
                    q_command[:ARM_AXES] - q_actual[:ARM_AXES],
                    -maximum_step,
                    maximum_step,
                )
                velocity = (q_actual - previous_actual) / dt
                previous_actual = q_actual.copy()
                actual_pose = frame_pose(model, data, frame_id, q_actual)
                tracking_error = float(
                    np.max(np.abs(q_command[:ARM_AXES] - q_actual[:ARM_AXES])),
                )
                max_tracking_error = max(max_tracking_error, tracking_error)
                max_speed = max(
                    max_speed,
                    float(np.max(np.abs(velocity[:ARM_AXES]))),
                )
                row: dict[str, float | str] = {
                    "elapsed_s": elapsed_total,
                    "phase": phase,
                    "x_m": float(actual_pose.translation[0]),
                    "y_m": float(actual_pose.translation[1]),
                    "z_m": float(actual_pose.translation[2]),
                }
                for index in range(ARM_AXES):
                    row[f"j{index + 1}_target_rad"] = float(q_command[index])
                    row[f"j{index + 1}_actual_rad"] = float(q_actual[index])
                    row[f"j{index + 1}_velocity_rad_s"] = float(velocity[index])
                writer.writerow(row)
                samples += 1

                if phase == "target_settle" and step == steps:
                    target_actual_pose = actual_pose.copy()
                if visualizer is not None and elapsed_total >= next_visual_time:
                    visualizer.update(q_actual)
                    visited.append(actual_pose.translation.copy())
                    visualizer.draw_actual_path(visited, color=0x00AAFF)
                    next_visual_time += 1.0 / 50.0
                if realtime:
                    deadline = wall_start + elapsed_total
                    time.sleep(max(0.0, deadline - time.monotonic()))
                elapsed_total += dt

    if target_actual_pose is None:
        raise RuntimeError("仿真没有记录目标停稳位姿")
    final_pose = frame_pose(model, data, frame_id, q_actual)
    target_position_error = float(
        np.linalg.norm(target_actual_pose.translation - plan.target_translation),
    )
    target_orientation_error = float(
        np.linalg.norm(
            pin.log3(target_actual_pose.rotation.T @ plan.target_rotation),
        ),
    )
    return SimulationResult(
        csv_path=csv_path,
        samples=samples,
        max_joint_tracking_error_rad=max_tracking_error,
        max_joint_speed_rad_s=max_speed,
        target_position_error_m=target_position_error,
        target_orientation_error_rad=target_orientation_error,
        return_joint_error_rad=float(
            np.max(np.abs(q_actual[:ARM_AXES] - plan.q_start[:ARM_AXES])),
        ),
        return_position_error_m=float(
            np.linalg.norm(final_pose.translation - plan.start_translation),
        ),
    )


def main() -> int:
    args = parse_args()
    config = SimulationConfig(
        rate_hz=float(args.rate_hz),
        delta_xyz_m=np.array([args.dx, args.dy, args.dz], dtype=float),
        move_duration_s=float(args.move_duration_s),
        settle_s=float(args.settle_s),
        velocity_limit_rad_s=float(args.velocity_limit),
        max_joint_step_rad=float(args.max_joint_step),
        start_arm_rad=np.asarray(args.start_joints, dtype=float),
        joint_target_rad=(
            None if args.joint_target is None
            else np.asarray(args.joint_target, dtype=float)
        ),
        joint_delta_rad=(
            None if args.joint_delta is None
            else np.asarray(args.joint_delta, dtype=float)
        ),
        target_xyz_m=(
            None if args.target_xyz is None
            else np.asarray(args.target_xyz, dtype=float)
        ),
        target_rpy_rad=(
            None if args.target_rpy is None
            else np.asarray(args.target_rpy, dtype=float)
        ),
    )
    validate_config(config)
    model = pin.buildModelFromUrdf(str(URDF_PATH))
    plan = make_plan(model, config)
    max_step = float(
        np.max(np.abs(plan.q_target[:ARM_AXES] - plan.q_start[:ARM_AXES])),
    )
    print("WIT POS_VEL 运动学验收（不访问串口/CAN）")
    print(f"目标类型={plan.target_kind}")
    print(f"频率={config.rate_hz:.1f} Hz，速度上限={config.velocity_limit_rad_s:.3f} rad/s")
    print(f"起点XYZ={np.array2string(plan.start_translation, precision=6)} m")
    print(f"目标XYZ={np.array2string(plan.target_translation, precision=6)} m")
    print(f"IK迭代={plan.ik_iterations}，误差={plan.ik_error:.3e}，最大关节变化={max_step:.6f} rad")
    for index in range(ARM_AXES):
        print(
            f"J{index + 1}: {plan.q_start[index]:+.6f} -> "
            f"{plan.q_target[index]:+.6f} rad",
        )

    visualizer = None
    if not args.headless:
        from wit_visualization.meshcat.visualizer import Visualizer

        visualizer = Visualizer(urdf_path=str(URDF_PATH))
        visualizer.update(plan.q_start)
        visualizer.show_ik_pose(
            plan.target_translation,
            plan.target_rotation,
            plan.q_start,
        )
        try:
            input("打开上面的 MeshCat 地址，确认红色目标点后按回车开始……")
        except EOFError:
            pass

    result = simulate(
        model,
        config,
        plan,
        visualizer=visualizer,
        realtime=not args.headless,
        log_dir=args.log_dir,
    )
    print("\n验收完成：")
    print(f"  样本数：{result.samples}")
    print(f"  最大关节跟踪误差：{result.max_joint_tracking_error_rad:.6f} rad")
    print(f"  最大关节速度：{result.max_joint_speed_rad_s:.6f} rad/s")
    print(f"  目标位置误差：{result.target_position_error_m * 1000.0:.3f} mm")
    print(f"  目标姿态误差：{result.target_orientation_error_rad:.6f} rad")
    print(f"  返回关节误差：{result.return_joint_error_rad:.6f} rad")
    print(f"  返回位置误差：{result.return_position_error_m * 1000.0:.3f} mm")
    print(f"  CSV：{result.csv_path}")

    passed = (
        result.max_joint_speed_rad_s <= config.velocity_limit_rad_s + 1.0e-9
        and result.target_position_error_m <= 0.0005
        and result.target_orientation_error_rad <= 0.001
        and result.return_joint_error_rad <= 1.0e-6
        and result.return_position_error_m <= 1.0e-6
    )
    print("  结论：" + ("PASS，可以进入失能预览阶段" if passed else "FAIL，不要上实机"))
    if visualizer is not None:
        try:
            input("按回车关闭 MeshCat 仿真……")
        except EOFError:
            pass
    return 0 if passed else 2


if __name__ == "__main__":
    raise SystemExit(main())
