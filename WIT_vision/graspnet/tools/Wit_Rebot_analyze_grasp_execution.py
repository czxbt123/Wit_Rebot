#!/usr/bin/env python3
"""Analyze one grasp result, plan, and witd trajectory log.

The report keeps camera optical depth separate from robot-base height.  It also
derives a smoothed TCP velocity/acceleration trace from the 200 Hz FK position
recorded by witd.  The raw log is never modified.
"""

from __future__ import annotations

import argparse
import csv
from itertools import groupby
import json
import math
import re
from pathlib import Path
import sys

import matplotlib.pyplot as plt
import numpy as np
import pinocchio as pin
import yaml


PROJECT_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(PROJECT_ROOT / "WIT_vision"))

from wit_vision.camera.selection import selected_camera_paths  # noqa: E402


ARM_STAGES = (
    "observation", "pregrasp", "grasp", "lift", "replace", "retreat", "observation_return",
)
GRIPPER_COLUMNS = (
    "j7_target_rad", "j7_command_rad", "j7_actual_rad", "j7_v_rad_s",
    "j7_tau_nm", "j7_control_mode", "gripper_contact_state",
)


def semantic_phases(raw: np.ndarray, target_q: np.ndarray, plan: dict) -> np.ndarray:
    """Match historical endpoints in sequence when the runtime has no phase labels."""
    phases = raw.astype(object)
    if not any(re.fullmatch(r"command_\d+_(move|settle)", phase) for phase in raw):
        return phases
    named = {item["name"]: np.asarray(item["arm_joints_rad"]) for item in plan["waypoints"]}
    observation = np.asarray(plan["current_arm_joints_rad"])
    goals = (
        observation, named["pregrasp"], named["grasp"], named["lift"],
        named["grasp"], named["pregrasp"], observation,
    )
    stage = -1
    accepted = {}
    for raw_phase, entries in groupby(enumerate(raw), key=lambda item: item[1]):
        indices = [index for index, _ in entries]
        match = re.fullmatch(r"(command_\d+)_(move|settle|gripper)", raw_phase)
        if match is None:
            continue
        prefix, step = match.groups()
        if step == "gripper":
            phases[indices] = "preopen_gripper" if stage < 2 else "legacy_gripper_position"
            continue
        if prefix not in accepted:
            settled = np.flatnonzero(raw == prefix + "_settle")
            target = target_q[settled[-1] if len(settled) else indices[-1]]
            # Retried targets can be trimmed by up to 0.0135 rad. Several
            # physically distinct stages share almost the same configuration.
            next_stage = stage + 1
            if next_stage < len(goals) and np.max(np.abs(target - goals[next_stage])) < 0.018:
                stage = next_stage
                accepted[prefix] = ARM_STAGES[stage]
            elif stage >= 0 and np.max(np.abs(target - goals[stage])) < 0.018:
                accepted[prefix] = ARM_STAGES[stage] + "_trim"
        if prefix in accepted:
            phases[indices] = accepted[prefix] + "_" + step
    return phases


def numeric(record: dict, field: str) -> float:
    return float(record.get(field) or "nan")


def json_finite(value):
    if isinstance(value, dict):
        return {key: json_finite(item) for key, item in value.items()}
    if isinstance(value, list):
        return [json_finite(item) for item in value]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def maximum(values: np.ndarray, axis=None):
    if values.shape[0] == 0:
        return np.full(values.shape[1:], np.nan) if axis == 0 else float("nan")
    return np.max(values, axis=axis)


def rms(values: np.ndarray) -> float:
    finite = values[np.isfinite(values)]
    return float(np.sqrt(np.mean(finite**2))) if finite.size else float("nan")


def arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--grasp-json", type=Path, required=True)
    parser.add_argument("--plan-json", type=Path, required=True)
    parser.add_argument("--hand-eye", type=Path, help="override the recorded hand-eye file for replay")
    parser.add_argument("--runtime-csv", type=Path, required=True)
    parser.add_argument("--compare-runtime-csv", type=Path,
                        help="second log from the same plan, typically another control mode")
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--smooth-window-ms", type=float, default=105.0)
    return parser.parse_args()


def load_yaml(path: Path) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8")) or {}


def moving_average(values: np.ndarray, samples: int) -> np.ndarray:
    if samples <= 1:
        return values.copy()
    if samples % 2 == 0:
        samples += 1
    pad = samples // 2
    kernel = np.ones(samples, dtype=np.float64) / samples
    if values.ndim == 1:
        padded = np.pad(values, (pad, pad), mode="edge")
        return np.convolve(padded, kernel, mode="valid")
    return np.column_stack(
        [moving_average(values[:, column], samples) for column in range(values.shape[1])]
    )


def fk_positions(model: pin.Model, frame_id: int, joints: np.ndarray) -> np.ndarray:
    data = model.createData()
    result = np.empty((len(joints), 3), dtype=np.float64)
    for index, q in enumerate(joints):
        pin.forwardKinematics(model, data, q)
        pin.updateFramePlacements(model, data)
        result[index] = data.oMf[frame_id].translation
    return result


def percentile(values: np.ndarray, value: float) -> float:
    finite = values[np.isfinite(values)]
    return float(np.percentile(finite, value)) if len(finite) else float("nan")


def phase_rows(phases: np.ndarray, name: str) -> np.ndarray:
    return np.flatnonzero(phases == name)


def tail_median(values: np.ndarray, time_s: np.ndarray, indices: np.ndarray, seconds: float) -> np.ndarray:
    if len(indices) == 0:
        return np.full(values.shape[1:], np.nan)
    start = time_s[indices[-1]] - seconds
    selected = indices[time_s[indices] >= start]
    return np.median(values[selected], axis=0)


def analyze(args: argparse.Namespace) -> dict:
    args.output_dir.mkdir(parents=True, exist_ok=True)
    grasp = json.loads(args.grasp_json.read_text(encoding="utf-8"))
    plan = json.loads(args.plan_json.read_text(encoding="utf-8"))
    capture = np.load(args.grasp_json.with_suffix(".npz"))

    active = load_yaml(PROJECT_ROOT / "configs/active.yaml")
    robot = load_yaml(PROJECT_ROOT / active["robot_profile"])
    description = robot["description"]
    urdf = (PROJECT_ROOT / description["urdf"]).resolve()
    tcp_frame = str(description["end_effector_frame"])
    model = pin.buildModelFromUrdf(str(urdf))
    frame_id = model.getFrameId(tcp_frame)

    with args.runtime_csv.open(newline="", encoding="utf-8") as handle:
        records = list(csv.DictReader(handle))
    if not records:
        raise ValueError("runtime CSV has no rows")

    time_s = np.asarray([float(row["elapsed_s"]) for row in records])
    raw_phases = np.asarray([row["phase"] for row in records])
    actual_q = np.asarray(
        [[numeric(row, f"j{j}_actual_rad") for j in range(1, 7)] for row in records]
    )
    target_q = np.asarray(
        [[numeric(row, f"j{j}_target_rad") for j in range(1, 7)] for row in records]
    )
    measured_v = np.asarray(
        [[numeric(row, f"j{j}_v_rad_s") for j in range(1, 7)] for row in records]
    )
    actual_xyz = np.asarray(
        [[numeric(row, name) for name in ("x_m", "y_m", "z_m")] for row in records]
    )
    phases = semantic_phases(raw_phases, target_q, plan)
    target_xyz = fk_positions(model, frame_id, target_q)

    periods = np.diff(time_s)
    positive_periods = periods[periods > 0]
    dt = float(np.median(positive_periods)) if len(positive_periods) else 0.005
    def derivative(values: np.ndarray) -> np.ndarray:
        return np.gradient(values, dt, axis=0) if len(values) > 1 else np.zeros_like(values)
    sample_rate_hz = 1.0 / dt
    smooth_samples = max(3, int(round(args.smooth_window_ms / 1000.0 / dt)))
    if smooth_samples % 2 == 0:
        smooth_samples += 1
    xyz_smooth = moving_average(actual_xyz, smooth_samples)
    # witd normally samples at 200 Hz, but a phase hand-off can emit two rows
    # with nearly identical elapsed timestamps.  Differentiate on the measured
    # median period so that this logging detail is not reported as a physical
    # velocity/acceleration spike.
    tcp_velocity = derivative(xyz_smooth)
    tcp_speed = np.linalg.norm(tcp_velocity, axis=1)
    tcp_accel_vector = derivative(tcp_velocity)
    tcp_acceleration = np.linalg.norm(moving_average(tcp_accel_vector, smooth_samples), axis=1)
    joint_velocity = moving_average(measured_v, smooth_samples)
    joint_acceleration = moving_average(
        derivative(joint_velocity),
        smooth_samples,
    )
    joint_error = target_q - actual_q
    tcp_error = target_xyz - actual_xyz
    tcp_error_norm = np.linalg.norm(tcp_error, axis=1)

    recorded = args.hand_eye or plan.get("hand_eye_path")
    hand_eye_path = (
        Path(recorded).expanduser() if recorded
        else selected_camera_paths()[1].with_name("hand_eye.yaml")
    )
    hand_eye = load_yaml(hand_eye_path)
    gripper_from_color = np.asarray(
        hand_eye["selected"]["gripper_from_camera"], dtype=np.float64
    )
    color_from_depth = np.asarray(
        capture["color_from_depth"] if "color_from_depth" in capture
        else load_yaml(hand_eye_path.with_name("factory_rgbd.yaml"))["depth_to_color"],
        dtype=np.float64,
    )
    current_q = np.asarray(plan["current_arm_joints_rad"], dtype=np.float64)
    data = model.createData()
    pin.forwardKinematics(model, data, current_q)
    pin.updateFramePlacements(model, data)
    base_from_gripper = data.oMf[frame_id].homogeneous
    base_from_depth = base_from_gripper @ gripper_from_color @ color_from_depth

    target_cloud_depth = np.asarray(capture["target_cloud"], dtype=np.float64)
    target_cloud_base = (
        target_cloud_depth @ base_from_depth[:3, :3].T + base_from_depth[:3, 3]
    )
    object_depth_z = target_cloud_depth[:, 2]
    object_base_median = np.median(target_cloud_base, axis=0)
    object_base_mean = np.mean(target_cloud_base, axis=0)

    waypoint_by_name = {item["name"]: item for item in plan["waypoints"]}
    planned_grasp_tcp = np.asarray(
        waypoint_by_name["grasp"]["base_from_tcp"], dtype=np.float64
    )[:3, 3]
    planned_grasp_depth_camera = np.asarray(
        grasp["frames"]["depth_optical_frame"][0]["translation_m"],
        dtype=np.float64,
    )
    planned_pregrasp_tcp = np.asarray(
        waypoint_by_name["pregrasp"]["base_from_tcp"], dtype=np.float64
    )[:3, 3]
    planned_lift_tcp = np.asarray(
        waypoint_by_name["lift"]["base_from_tcp"], dtype=np.float64
    )[:3, 3]
    grasp_indices = np.flatnonzero(np.isin(phases, ("grasp_settle", "grasp_trim_settle")))
    close_indices = phase_rows(phases, "gripper_close")
    lift_indices = np.flatnonzero(np.isin(phases, ("lift_settle", "lift_trim_settle")))
    actual_grasp_tcp = tail_median(actual_xyz, time_s, grasp_indices, 0.5)
    actual_close_tcp = tail_median(actual_xyz, time_s, close_indices, 0.5)
    actual_lift_tcp = tail_median(actual_xyz, time_s, lift_indices, 0.5)

    support_normal = np.asarray(plan["support_plane_base"]["normal"], dtype=np.float64)
    support_normal /= np.linalg.norm(support_normal)
    support_offset = float(plan["support_plane_base"]["offset_m"])
    planned_tcp_support_height = float(support_normal @ planned_grasp_tcp + support_offset)
    actual_tcp_support_height = float(support_normal @ actual_close_tcp + support_offset)
    object_support_height = float(support_normal @ object_base_median + support_offset)
    actual_lift_distance = float(support_normal @ (actual_lift_tcp - actual_close_tcp))

    phase_summary = []
    for phase, rows in groupby(enumerate(phases), key=lambda item: item[1]):
        indices = np.asarray([index for index, _ in rows])
        phase_summary.append(
            {
                "phase": phase,
                "raw_phase": raw_phases[indices[0]],
                "meaning": phase.replace("_", " "),
                "start_target_rad": target_q[indices[0]].tolist(),
                "end_target_rad": target_q[indices[-1]].tolist(),
                "start_s": float(time_s[indices[0]]),
                "end_s": float(time_s[indices[-1]]),
                "duration_s": float(time_s[indices[-1]] - time_s[indices[0]]),
                "tcp_speed_p95_m_s": percentile(tcp_speed[indices], 95),
                "tcp_speed_max_m_s": float(np.max(tcp_speed[indices])),
                "tcp_accel_p95_m_s2": percentile(tcp_acceleration[indices], 95),
                "tcp_accel_max_m_s2": float(np.max(tcp_acceleration[indices])),
                "joint_speed_max_rad_s": float(np.max(np.abs(joint_velocity[indices]))),
                "joint_accel_p95_rad_s2": percentile(np.abs(joint_acceleration[indices]), 95),
                "joint_accel_max_rad_s2": float(np.max(np.abs(joint_acceleration[indices]))),
                "joint_error_rms_rad": float(np.sqrt(np.mean(joint_error[indices] ** 2))),
                "joint_error_max_rad": float(np.max(np.abs(joint_error[indices]))),
                "tcp_error_rms_mm": rms(tcp_error_norm[indices]) * 1000.0,
                "tcp_error_p95_mm": percentile(tcp_error_norm[indices], 95) * 1000.0,
                "tcp_error_end_mm": float(tcp_error_norm[indices[-1]] * 1000.0),
            }
        )

    core_stages = ARM_STAGES[1:-1]
    physical_motion_phases = [stage + suffix for stage in core_stages
                              for suffix in ("_move", "_trim_move")]
    move_indices = np.flatnonzero(np.isin(phases, physical_motion_phases))
    pregrasp_indices = phase_rows(phases, "pregrasp_move")
    retreat_indices = np.flatnonzero(np.isin(phases, ("retreat_settle", "retreat_trim_settle")))
    core_start = float(time_s[pregrasp_indices[0]]) if len(pregrasp_indices) else float("nan")
    core_end = float(time_s[retreat_indices[-1]]) if len(retreat_indices) else float("nan")
    cycle_end = core_end if len(retreat_indices) else float(time_s[-1])
    core_indices = np.flatnonzero((time_s >= core_start) & (time_s <= cycle_end) &
                                  np.asarray([not p.startswith("exit_safe_home") for p in phases]))
    physical_motion_s = sum(
        item["duration_s"] for item in phase_summary if item["phase"] in physical_motion_phases
    )

    endpoints = {}
    for stage, name in (("grasp", "grasp"), ("lift", "lift"), ("replace", "grasp")):
        reviewed = np.asarray(waypoint_by_name[name]["base_from_tcp"])[:3, 3]
        endpoints[stage] = {}
        for attempt, suffix in (("first", "_settle"), ("retry", "_trim_settle")):
            indices = phase_rows(phases, stage + suffix)
            settled_xyz = tail_median(actual_xyz, time_s, indices, 0.5)
            endpoints[stage][attempt + "_error_mm"] = float(np.linalg.norm(settled_xyz - reviewed) * 1000)

    j7_columns = [column for column in GRIPPER_COLUMNS if column in records[0]]
    terminal_contact = [records[index].get("gripper_contact_state")
                        for index in phase_rows(phases, "gripper_hold")]
    mode = next((mode for mode in ("posvel", "mit") if f"_{mode}_" in args.runtime_csv.name), None)
    # Count transitions at the reported J5 resolution on steady intervals only.
    quantum = 2 * np.pi / 10000
    j5_transitions = 0
    for phase, rows in groupby(enumerate(phases), key=lambda item: item[1]):
        indices = np.asarray([index for index, _ in rows])
        if phase.endswith("_settle"):
            selected = indices[time_s[indices] >= time_s[indices[-1]] - 0.5]
            counts = np.rint(actual_q[selected, 4] / quantum)
            j5_transitions += int(np.count_nonzero(np.abs(np.diff(counts)) == 1))

    summary = {
        "source": {
            "grasp_json": str(args.grasp_json.resolve()),
            "plan_json": str(args.plan_json.resolve()),
            "runtime_csv": str(args.runtime_csv.resolve()),
            "sample_count": len(records),
            "control_mode": mode,
            "legacy_phase_inference": bool(np.any(raw_phases != phases)),
            "core_through_retreat_recorded": bool(len(retreat_indices)),
            "sample_rate_hz": sample_rate_hz,
            "smoothing_window_ms": smooth_samples * dt * 1000.0,
        },
        "object": {
            "class_name": grasp["target"]["selected"]["class_name"],
            "confidence": float(grasp["target"]["selected"]["score"]),
            "camera_depth_median_m": float(np.median(object_depth_z)),
            "camera_depth_mean_m": float(np.mean(object_depth_z)),
            "camera_depth_p05_m": percentile(object_depth_z, 5),
            "camera_depth_p95_m": percentile(object_depth_z, 95),
            "base_center_median_m": object_base_median.tolist(),
            "base_center_mean_m": object_base_mean.tolist(),
            "height_over_support_m": object_support_height,
            "fitted_height_m": float(
                grasp["target"]["support_surface"]["target_height_m"]
            ),
            "hand_eye_static_board_translation_rms_m": float(
                hand_eye["selected"]["metrics"]["static_board_translation_rms_m"]
            ),
        },
        "tcp": {
            "planned_grasp_depth_camera_m": planned_grasp_depth_camera.tolist(),
            "planned_pregrasp_base_m": planned_pregrasp_tcp.tolist(),
            "planned_grasp_base_m": planned_grasp_tcp.tolist(),
            "actual_grasp_before_close_base_m": actual_grasp_tcp.tolist(),
            "actual_grasp_during_close_base_m": actual_close_tcp.tolist(),
            "planned_lift_base_m": planned_lift_tcp.tolist(),
            "actual_lift_base_m": actual_lift_tcp.tolist(),
            "planned_grasp_minus_object_center_m": (
                planned_grasp_tcp - object_base_median
            ).tolist(),
            "actual_close_minus_object_center_m": (
                actual_close_tcp - object_base_median
            ).tolist(),
            "planned_grasp_support_height_m": planned_tcp_support_height,
            "actual_close_support_height_m": actual_tcp_support_height,
            "actual_lift_distance_m": actual_lift_distance,
            "planned_vs_actual_close_error_m": float(
                np.linalg.norm(actual_close_tcp - planned_grasp_tcp)
            ),
        },
        "endpoint_error_mm": endpoints,
        "gripper": {
            "close_sample_count": len(close_indices),
            "closing_result": terminal_contact[-1] if terminal_contact else None,
            "close_peak_abs_motor_torque_nm": maximum(np.abs(np.asarray([
                numeric(records[index], "j7_tau_nm") for index in close_indices
            ]))),
        },
        "j5": {"reference_rad_per_count": quantum, "settled_one_count_transitions": j5_transitions},
        "timing": {
            "full_log_s": float(time_s[-1] - time_s[0]),
            "grasp_cycle_pregrasp_to_retreat_s": core_end - core_start,
            "commanded_arm_motion_s": physical_motion_s,
        },
        "motion": {
            "core_tcp_speed_p95_m_s": percentile(tcp_speed[core_indices], 95),
            "core_tcp_speed_max_m_s": float(maximum(tcp_speed[core_indices])),
            "moving_tcp_speed_p95_m_s": percentile(tcp_speed[move_indices], 95),
            "moving_tcp_speed_max_m_s": float(maximum(tcp_speed[move_indices])),
            "core_tcp_accel_p95_m_s2": percentile(tcp_acceleration[core_indices], 95),
            "core_tcp_accel_max_m_s2": float(maximum(tcp_acceleration[core_indices])),
            "moving_tcp_accel_p95_m_s2": percentile(tcp_acceleration[move_indices], 95),
            "moving_tcp_accel_max_m_s2": float(maximum(tcp_acceleration[move_indices])),
            "moving_joint_speed_max_rad_s": float(
                maximum(np.abs(joint_velocity[move_indices]))
            ),
            "moving_joint_speed_max_by_joint_rad_s": maximum(
                np.abs(joint_velocity[move_indices]), axis=0
            ).tolist(),
            "moving_joint_accel_p95_rad_s2": percentile(
                np.abs(joint_acceleration[move_indices]), 95
            ),
            "moving_joint_accel_max_rad_s2": float(
                maximum(np.abs(joint_acceleration[move_indices]))
            ),
            "moving_joint_accel_max_by_joint_rad_s2": maximum(
                np.abs(joint_acceleration[move_indices]), axis=0
            ).tolist(),
        },
        "accuracy": {
            "core_joint_error_rms_rad": rms(joint_error[core_indices]),
            "core_joint_error_max_rad": float(
                maximum(np.abs(joint_error[core_indices]))
            ),
            "core_tcp_tracking_error_rms_mm": rms(tcp_error_norm[core_indices]) * 1000.0,
            "core_tcp_tracking_error_p95_mm": percentile(tcp_error_norm[core_indices], 95)
            * 1000.0,
            "final_grasp_tcp_error_mm": float(
                np.linalg.norm(actual_close_tcp - planned_grasp_tcp) * 1000.0
            ),
            "measurement_scope": (
                "TCP tracking is FK from motor feedback, not external metrology; "
                "object base coordinates additionally include hand-eye uncertainty."
            ),
        },
    }

    (args.output_dir / "summary.json").write_text(
        json.dumps(json_finite(summary), ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )

    with (args.output_dir / "phase_summary.csv").open(
        "w", newline="", encoding="utf-8"
    ) as handle:
        writer = csv.DictWriter(handle, fieldnames=list(phase_summary[0]))
        writer.writeheader()
        writer.writerows(phase_summary)

    trajectory_header = [
        "time_s",
        "phase",
        "meaning",
        "tcp_target_x_m",
        "tcp_target_y_m",
        "tcp_target_z_m",
        "tcp_actual_x_m",
        "tcp_actual_y_m",
        "tcp_actual_z_m",
        "tcp_error_mm",
        "tcp_speed_m_s",
        "tcp_acceleration_m_s2",
    ]
    for joint in range(1, 7):
        trajectory_header.extend(
            [
                f"j{joint}_target_rad",
                f"j{joint}_actual_rad",
                f"j{joint}_error_rad",
                f"j{joint}_velocity_rad_s",
                f"j{joint}_acceleration_rad_s2",
            ]
        )
    with (args.output_dir / "trajectory_processed.csv").open(
        "w", newline="", encoding="utf-8"
    ) as handle:
        writer = csv.writer(handle)
        writer.writerow(trajectory_header + j7_columns)
        for index in range(len(records)):
            row = [
                time_s[index],
                phases[index],
                phases[index].replace("_", " "),
                *target_xyz[index],
                *actual_xyz[index],
                tcp_error_norm[index] * 1000.0,
                tcp_speed[index],
                tcp_acceleration[index],
            ]
            for joint in range(6):
                row.extend(
                    [
                        target_q[index, joint],
                        actual_q[index, joint],
                        joint_error[index, joint],
                        joint_velocity[index, joint],
                        joint_acceleration[index, joint],
                    ]
                )
            writer.writerow(row + [records[index].get(field, "") for field in j7_columns])

    fig, axes = plt.subplots(4, 1, figsize=(16, 13), sharex=True)
    axes[0].plot(time_s, target_xyz[:, 2] * 1000.0, label="Target TCP Z", linewidth=1.5)
    axes[0].plot(time_s, actual_xyz[:, 2] * 1000.0, label="Actual TCP Z", linewidth=1.0)
    axes[0].set_ylabel("Z (mm)")
    axes[0].legend(loc="upper right")
    axes[0].grid(alpha=0.25)
    axes[1].plot(time_s, tcp_error_norm * 1000.0, color="#D55E00", linewidth=1.0)
    axes[1].set_ylabel("TCP error (mm)")
    axes[1].grid(alpha=0.25)
    axes[2].plot(time_s, tcp_speed * 1000.0, color="#0072B2", linewidth=1.0)
    axes[2].set_ylabel("TCP speed (mm/s)")
    axes[2].grid(alpha=0.25)
    axes[3].plot(time_s, tcp_acceleration, color="#009E73", linewidth=1.0)
    axes[3].set_ylabel("TCP acceleration (m/s²)")
    axes[3].set_xlabel("Elapsed time (s)")
    axes[3].grid(alpha=0.25)
    for axis in axes:
        for item in phase_summary:
            if item["phase"].endswith("_move") or item["phase"] in ("gripper_close", "release", "emergency_release"):
                axis.axvline(item["start_s"], color="#999999", alpha=0.22, linewidth=0.8)
    fig.suptitle("Grasp execution trace")
    fig.tight_layout()
    fig.savefig(args.output_dir / "grasp_execution_curves.png", dpi=160)
    plt.close(fig)

    return {"summary": summary, "phases": phase_summary}


def main() -> int:
    args = arguments()
    if args.compare_runtime_csv is None:
        result = analyze(args)
        print(json.dumps(json_finite(result["summary"]), ensure_ascii=False, indent=2))
        return 0
    output_dir = args.output_dir
    first = analyze(argparse.Namespace(**{**vars(args), "output_dir": output_dir / "first"}))
    second = analyze(argparse.Namespace(**{
        **vars(args), "output_dir": output_dir / "second", "runtime_csv": args.compare_runtime_csv,
    }))
    pairs = []
    for stage in ARM_STAGES:
        phase = stage + "_move"
        left = next((item for item in first["phases"] if item["phase"] == phase), None)
        right = next((item for item in second["phases"] if item["phase"] == phase), None)
        if left is None or right is None:
            continue
        matches = all(
            np.allclose(left[key], right[key], atol=0.002, rtol=0.0)
            for key in ("start_target_rad", "end_target_rad")
        )
        pairs.append({
            "phase": phase,
            "first_duration_s": left["duration_s"],
            "second_duration_s": right["duration_s"],
            "same_nominal_timing": bool(matches and abs(left["duration_s"] - right["duration_s"]) <= 0.02),
            "first_tcp_p95_mm": left["tcp_error_p95_mm"],
            "second_tcp_p95_mm": right["tcp_error_p95_mm"],
        })
    comparison = {
        "first": first["summary"], "second": second["summary"], "paired_motion": pairs,
    }
    report = json.dumps(json_finite(comparison), ensure_ascii=False, indent=2, allow_nan=False)
    (output_dir / "comparison.json").write_text(report + "\n", encoding="utf-8")
    print(f"A/B report saved to {output_dir / 'comparison.json'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
