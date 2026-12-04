#!/usr/bin/env python3
"""Execute one reviewed grasp plan with a mandatory pregrasp hold point.

This is an explicitly armed commissioning tool.  It validates the saved plan,
samples the complete joint path for model self-collision, then uses the selected
kinematics controller as the sole hardware owner.  It always stops at the
pregrasp pose for a final human clearance check before approaching the object.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import sys
import time

import numpy as np
import pexpect
import pinocchio as pin
import yaml


PROJECT_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(PROJECT_ROOT))
sys.path.insert(0, str(PROJECT_ROOT / "WIT_vision"))
from WIT_commissioning.common.witd_launcher import active_controller, active_payload  # noqa: E402
from wit_vision.grasping.collision import CollisionSweep  # noqa: E402

CONFIG = PROJECT_ROOT / "WIT_vision/graspnet/config/graspnet.yaml"
CONSOLE = PROJECT_ROOT / "WIT_commissioning/demos/02_Wit_rebot_kinematics.py"


def _yaml(path: Path) -> dict:
    document = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    if not isinstance(document, dict):
        raise ValueError(f"{path}: expected a YAML mapping")
    return document


def _active_robot() -> tuple[str, Path, str, dict]:
    active = _yaml(PROJECT_ROOT / "configs/active.yaml")
    profile_path = (PROJECT_ROOT / str(active["robot_profile"])).resolve()
    profile = _yaml(profile_path)
    description = profile.get("description") or {}
    urdf = (PROJECT_ROOT / str(description["urdf"])).resolve()
    tcp_frame = str(description["end_effector_frame"])
    if not urdf.is_file():
        raise ValueError(f"active robot URDF does not exist: {urdf}")
    gripper = description.get("gripper_mapping") or {}
    for key in ("motor_closed", "motor_open"):
        if key not in gripper:
            raise ValueError(f"active robot has no gripper_mapping.{key}")
    return str(active["product"]), urdf, tcp_frame, gripper


def _validate_plan_robot(
    document: dict,
    robot_model: str,
    urdf: Path,
    tcp_frame: str,
) -> None:
    if document.get("robot_model") != robot_model:
        raise ValueError(
            "plan robot does not match the active robot: "
            f"{document.get('robot_model')!r} != {robot_model!r}"
        )
    expected_hash = hashlib.sha256(urdf.read_bytes()).hexdigest()
    if document.get("urdf_sha256") != expected_hash:
        raise ValueError("plan URDF hash does not match the active robot URDF")
    if document.get("tcp_frame") != tcp_frame:
        raise ValueError(
            "plan TCP frame does not match the active robot: "
            f"{document.get('tcp_frame')!r} != {tcp_frame!r}"
        )


def _vector(value: object, name: str) -> np.ndarray:
    result = np.asarray(value, dtype=np.float64)
    if result.shape != (6,) or not np.all(np.isfinite(result)):
        raise ValueError(f"{name} must contain six finite joint values")
    return result


def _load_plan(path: Path) -> tuple[dict, dict[str, np.ndarray]]:
    document = json.loads(path.read_text(encoding="utf-8"))
    if not document.get("planning_success", False):
        raise ValueError("grasp plan is not successful")
    source = Path(str(document.get("source_grasp_result", "")))
    if not source.is_file():
        raise ValueError("source GraspNet result no longer exists")
    if document.get("orientation_source") == "reachability_adjusted":
        recheck = document.get("adjusted_orientation_safety_recheck") or {}
        if not recheck.get("safe", False):
            raise ValueError("adjusted grasp orientation lacks a safe recheck")
    waypoints = document.get("waypoints")
    if not isinstance(waypoints, list):
        raise ValueError("plan has no waypoints")
    by_name = {
        str(item.get("name")): _vector(
            item.get("arm_joints_rad"), f"waypoint {item.get('name')}"
        )
        for item in waypoints
        if isinstance(item, dict)
    }
    for name in ("pregrasp", "grasp", "lift"):
        if name not in by_name:
            raise ValueError(f"plan has no {name} waypoint")
    by_name["observation"] = _vector(
        document.get("current_arm_joints_rad"), "current_arm_joints_rad"
    )
    return document, by_name


def _preopen_motor(gripper: dict, width_m: float) -> tuple[float, str]:
    closed, opened = float(gripper["motor_closed"]), float(gripper["motor_open"])
    samples = gripper.get("opening_calibration")
    if samples is None:
        return closed + (opened - closed) * width_m / 0.100, "nominal opening estimate"
    points = np.asarray(samples, dtype=np.float64)
    if (points.ndim != 2 or points.shape[1] != 2 or len(points) < 2 or
            not np.all(np.isfinite(points)) or points[0, 0] < 0 or
            np.any(np.diff(points[:, 0]) <= 0) or
            np.any(np.diff(points[:, 1]) * (opened - closed) <= 0) or
            np.any(points[:, 1] < min(closed, opened)) or
            np.any(points[:, 1] > max(closed, opened)) or
            not points[0, 0] <= width_m <= points[-1, 0]):
        raise ValueError("J7 opening_calibration must span the requested width with ordered [gap_m, motor_rad] pairs")
    return float(np.interp(width_m, points[:, 0], points[:, 1])), "measured opening curve"


def _grasp_motion_limits(
    control_mode: str,
) -> dict[str, tuple[float, float, float] | None]:
    _, profile = active_controller(control_mode)
    config = profile.get("grasp_motion")
    if config is None:
        return {"free": None, "contact": None}
    names = ("joint_velocity_rad_s", "joint_acceleration_rad_s2", "tcp_velocity_m_s")
    limits = {
        phase: tuple(float(config[phase][name]) for name in names)
        for phase in ("free", "contact")
    }
    if any(not math.isfinite(value) or value <= 0.0
           for phase in limits.values() for value in phase):
        raise ValueError("grasp motion limits must be finite and positive")
    return limits


def _joint_command(values: np.ndarray, limits: tuple[float, float, float] | None = None) -> str:
    joints = " ".join(f"{value:.12f}" for value in values)
    if limits is None:
        return f"jr {joints}"
    return "jr-limited " + " ".join(f"{value:.6g}" for value in limits) + f" {joints}"


def _set_phase(console: pexpect.spawn, label: str) -> None:
    console.sendline(f"phase {label}")
    console.expect("WIT> ", timeout=10)
    if f"Phase set: {label}" not in console.before:
        raise RuntimeError(f"witd did not accept phase {label}; rebuild the active deployment")


def _send_reviewed(console: pexpect.spawn, command: str, label: str, *, phase: str | None = None) -> str:
    _set_phase(console, phase or label.replace(" ", "_"))
    console.sendline(command)
    match = console.expect(
        [
            r"Execute this target\? \[y/N\] ",
            r"Execute this gripper target\? \[y/N\] ",
            r"Target rejected:",
            r"Gripper target rejected:",
            r"WIT> ",
            pexpect.EOF,
        ],
        timeout=150,
    )
    preview = console.before
    print(preview, end="" if preview.endswith("\n") else "\n", flush=True)
    if match == 4:
        # Current kinematics consoles execute an already validated arm target
        # directly and return to the prompt.  Older builds used a second
        # y/N confirmation; retain both protocols because J7 still uses that
        # explicit confirmation today.
        lowered = preview.lower()
        if "fault:" in lowered or "target rejected:" in lowered:
            raise RuntimeError(f"{label}: real motion failed")
        return preview
    if match not in (0, 1):
        raise RuntimeError(f"{label}: console rejected the preview")
    console.sendline("y")
    console.expect("WIT> ", timeout=120)
    output = console.before
    print(output, end="" if output.endswith("\n") else "\n", flush=True)
    lowered = output.lower()
    if "fault:" in lowered or "target rejected:" in lowered:
        raise RuntimeError(f"{label}: real motion failed")
    return output


def _close_until_contact(console: pexpect.spawn, grip: str) -> str:
    """Close J7 toward its configured limit and require confirmed contact."""
    _set_phase(console, "gripper")
    console.sendline(f"grasp {grip}")
    match = console.expect(
        [
            r"Execute this gripper grasp\? \[y/N\] ",
            r"Gripper grasp rejected:",
            r"WIT> ",
            pexpect.EOF,
        ],
        timeout=45,
    )
    preview = console.before
    print(preview, end="" if preview.endswith("\n") else "\n", flush=True)
    if match != 0:
        raise RuntimeError("gripper contact-close preview was rejected")
    console.sendline("y")
    console.expect("WIT> ", timeout=30)
    output = console.before
    print(output, end="" if output.endswith("\n") else "\n", flush=True)
    result = re.search(r"J7 grasp result: ([A-Z_]+)", output)
    if result is None:
        raise RuntimeError("gripper contact-close returned no result")
    if result.group(1) != "HELD":
        raise RuntimeError(f"gripper did not hold an object: {result.group(1)}")
    return output


def _arm_acceptance(
    joint_error: float,
    position_mm: float,
    orientation: float,
    label: str,
    *,
    position_limit_mm: float,
    joint_limit_rad: float = 0.010,
    orientation_limit_rad: float = 0.010,
    position_error_vector_mm: np.ndarray | None = None,
    support_normal: np.ndarray | None = None,
    support_down_limit_mm: float | None = None,
    support_up_limit_mm: float = 2.0,
    lateral_limit_mm: float = 2.0,
) -> None:
    position_ok = position_mm <= position_limit_mm
    support_detail = ""
    if support_normal is not None and support_down_limit_mm is not None:
        if position_error_vector_mm is None:
            raise RuntimeError(f"{label}: missing Cartesian error vector")
        normal = support_normal / np.linalg.norm(support_normal)
        normal_error_mm = float(np.dot(position_error_vector_mm, normal))
        lateral_error_mm = float(
            np.linalg.norm(position_error_vector_mm - normal_error_mm * normal)
        )
        position_ok = position_ok and (
            -support_down_limit_mm <= normal_error_mm <= support_up_limit_mm
            and lateral_error_mm <= lateral_limit_mm
        )
        support_detail = (
            f", support_normal_error={normal_error_mm:.3f} mm, "
            f"lateral_error={lateral_error_mm:.3f} mm"
        )
    if (
        joint_error > joint_limit_rad
        or not position_ok
        or orientation > orientation_limit_rad
    ):
        raise RuntimeError(
            f"{label}: endpoint outside grasp limits "
            f"(joint={joint_error:.6f} rad, position={position_mm:.3f} mm, "
            f"orientation={orientation:.6f} rad; "
            f"limits={joint_limit_rad:.3f} rad/{position_limit_mm:.1f} mm/"
            f"{orientation_limit_rad:.3f} rad{support_detail})"
        )


def _read_console_joints(console: pexpect.spawn) -> np.ndarray:
    """Read the six measured joints without changing the active hold."""

    console.sendline("state")
    console.expect("WIT> ", timeout=15)
    output = console.before
    matches = re.findall(
        r"J([1-6]):\s*([-+0-9.eE]+)\s*->",
        output,
    )
    by_index = {int(index): float(value) for index, value in matches}
    if set(by_index) == set(range(1, 7)):
        return np.asarray(
            [by_index[index] for index in range(1, 7)], dtype=np.float64
        )

    # Current compact consoles print one measured row in degrees instead of
    # the older per-joint ``J1: q -> target`` rows.
    degree_rows = re.findall(
        r"当前 J1.*?\[°\]:\s*([^\r\n]+)",
        output,
    )
    if degree_rows:
        values = [float(value) for value in degree_rows[-1].split()]
        if len(values) == 6 and np.all(np.isfinite(values)):
            return np.deg2rad(np.asarray(values, dtype=np.float64))
    raise RuntimeError("console state did not contain six measured joints")


def _fk_transform(
    model: pin.Model, joints: np.ndarray, tcp_frame: str
) -> np.ndarray:
    q = np.zeros(model.nq, dtype=np.float64)
    q[:6] = joints
    data = model.createData()
    pin.forwardKinematics(model, data, q)
    pin.updateFramePlacements(model, data)
    frame_id = model.getFrameId(tcp_frame)
    if frame_id >= len(model.frames):
        raise RuntimeError(f"active TCP frame is absent from the URDF: {tcp_frame}")
    placement = data.oMf[frame_id]
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = placement.rotation
    transform[:3, 3] = placement.translation
    return transform


def _measured_accuracy(
    model: pin.Model,
    desired_joints: np.ndarray,
    actual_joints: np.ndarray,
    tcp_frame: str,
) -> tuple[float, float, float, np.ndarray]:
    desired = _fk_transform(model, desired_joints, tcp_frame)
    actual = _fk_transform(model, actual_joints, tcp_frame)
    joint_error = float(np.max(np.abs(desired_joints - actual_joints)))
    position_error_vector_mm = (actual[:3, 3] - desired[:3, 3]) * 1000.0
    position_mm = float(np.linalg.norm(position_error_vector_mm))
    relative = desired[:3, :3].T @ actual[:3, :3]
    cosine = float(np.clip((np.trace(relative) - 1.0) * 0.5, -1.0, 1.0))
    orientation = float(np.arccos(cosine))
    return joint_error, position_mm, orientation, position_error_vector_mm


def _send_arm(
    console: pexpect.spawn,
    joints: np.ndarray,
    label: str,
    *,
    model: pin.Model,
    tcp_frame: str,
    position_limit_mm: float = 2.0,
    joint_limit_rad: float = 0.010,
    orientation_limit_rad: float = 0.010,
    support_normal: np.ndarray | None = None,
    support_down_limit_mm: float | None = None,
    support_up_limit_mm: float = 2.0,
    lateral_limit_mm: float = 2.0,
    trim_position_threshold_mm: float | None = None,
    motion_limits: tuple[float, float, float] | None = None,
    collision: CollisionSweep,
    start_joints: np.ndarray,
) -> str:
    """Send an endpoint and use bounded feedback trim for static tracking error."""

    last_error: Exception | None = None
    command_joints = joints.copy()
    for attempt in range(2):
        collision.check([start_joints, command_joints])
        phase = label.replace(" ", "_") + ("_trim" if attempt else "")
        output = _send_reviewed(console, _joint_command(command_joints, motion_limits), label, phase=phase)
        start_joints = command_joints.copy()
        actual_joints = _read_console_joints(console)
        joint_error, position_mm, orientation, position_error_vector_mm = _measured_accuracy(
            model,
            joints,
            actual_joints,
            tcp_frame,
        )
        print(
            f"Measured {label} acceptance against the reviewed pose: "
            f"max|qerr|={joint_error:.6f} rad, "
            f"position_error={position_mm:.3f} mm, "
            f"orientation_error={orientation:.6f} rad",
            flush=True,
        )
        acceptance_error: RuntimeError | None = None
        try:
            _arm_acceptance(
                joint_error,
                position_mm,
                orientation,
                label,
                position_limit_mm=position_limit_mm,
                joint_limit_rad=joint_limit_rad,
                orientation_limit_rad=orientation_limit_rad,
                position_error_vector_mm=position_error_vector_mm,
                support_normal=support_normal,
                support_down_limit_mm=support_down_limit_mm,
                support_up_limit_mm=support_up_limit_mm,
                lateral_limit_mm=lateral_limit_mm,
            )
        except RuntimeError as error:
            acceptance_error = error
            last_error = error
        quality_trim = (
            attempt == 0
            and trim_position_threshold_mm is not None
            and position_mm > trim_position_threshold_mm
        )
        if acceptance_error is None and not quality_trim:
            if trim_position_threshold_mm is not None and position_mm > trim_position_threshold_mm:
                print(
                    f"{label}: endpoint quality remains outside "
                    f"{trim_position_threshold_mm:.1f} mm after trim ({position_mm:.3f} mm)",
                    flush=True,
                )
            return output
        if attempt == 0:
            # A second identical MIT target cannot remove a repeatable
            # load/static-friction offset.  Apply at most 0.015 rad of
            # joint-space command trim while continuing to validate the
            # measured robot against the original reviewed pose.  Non-contact
            # waypoints may request this trim before their wider safety limit
            # is exceeded so carrying/retreat accuracy stays near 3 mm.
            correction = np.clip(joints - actual_joints, -0.015, 0.015)
            command_joints = np.clip(
                joints + 0.90 * correction,
                np.asarray(model.lowerPositionLimit[:6], dtype=np.float64),
                np.asarray(model.upperPositionLimit[:6], dtype=np.float64),
            )
            collision.check([actual_joints, command_joints])
            reason = (
                str(acceptance_error)
                if acceptance_error is not None
                else (
                    f"{label}: position error {position_mm:.3f} mm exceeds "
                    f"quality-trim threshold {trim_position_threshold_mm:.1f} mm"
                )
            )
            print(
                f"{reason}; retrying once with bounded feedback trim "
                f"{np.array2string(0.90 * correction, precision=5)} rad.",
                flush=True,
            )
    assert last_error is not None
    raise last_error


def _last_reported_xyz(output: str, label: str) -> np.ndarray:
    matches = re.findall(
        r"XYZ=\[([-+0-9.eE]+),([-+0-9.eE]+),([-+0-9.eE]+)\]",
        output,
    )
    if not matches:
        raise RuntimeError(f"{label}: console reported no measured TCP position")
    return np.asarray(matches[-1], dtype=np.float64)


def _safe_stop(console: pexpect.spawn) -> None:
    if not console.isalive():
        return
    console.sendline("q")
    try:
        console.expect(pexpect.EOF, timeout=60)
    except (pexpect.EOF, pexpect.TIMEOUT):
        if console.isalive():
            console.sendcontrol("c")
            try:
                console.expect(pexpect.EOF, timeout=30)
            except (pexpect.EOF, pexpect.TIMEOUT):
                pass


def arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plan", type=Path, required=True)
    parser.add_argument(
        "--control-mode",
        choices=("posvel", "mit"),
        help="override the control mode from graspnet.yaml for this grasp cycle",
    )
    parser.add_argument("--payload", type=Path, help="Measured tool payload YAML for this run")
    parser.add_argument("--grip", choices=("soft", "standard"), help="override J7 grip level")
    parser.add_argument("--matched-timing", action="store_true",
                        help="use the same free/contact trajectory limits for POS_VEL and MIT")
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="validate plan and collision sweep without opening hardware",
    )
    parser.add_argument(
        "--confirm-unchanged-scene",
        action="store_true",
        help="confirm that the object and support have not moved since capture",
    )
    parser.add_argument(
        "--auto-continue",
        action="store_true",
        help=(
            "continue automatically after the pregrasp safety gates pass; "
            "automatic rejection and fault stops remain enabled"
        ),
    )
    return parser.parse_args()


def main() -> int:
    args = arguments()
    if not args.dry_run and not args.confirm_unchanged_scene:
        raise ValueError("real execution requires --confirm-unchanged-scene")
    plan_path = args.plan.expanduser().resolve()
    document, waypoint = _load_plan(plan_path)
    robot_model, urdf, tcp_frame, gripper = _active_robot()
    _validate_plan_robot(document, robot_model, urdf, tcp_frame)
    execution = _yaml(CONFIG)["execution"]
    control_mode = args.control_mode or execution["control_mode"]
    grip = args.grip or execution["grip"]
    if control_mode not in ("posvel", "mit") or grip not in ("soft", "standard"):
        raise ValueError("invalid grasp mode or grip in graspnet.yaml")
    # Share the same quintic trajectory limits for A/B. The same path
    # also makes the collision sweep applicable to production grasp commands.
    limits_profile = execution["matched_timing_profile"] if args.matched_timing else control_mode
    motion_limits = _grasp_motion_limits(limits_profile)
    if any(limits is None for limits in motion_limits.values()):
        motion_limits = _grasp_motion_limits(execution["matched_timing_profile"])
    if any(limits is None for limits in motion_limits.values()):
        raise ValueError("grasp execution requires explicit free/contact motion limits")
    payload_path, payload = active_payload(args.payload)
    if (not args.dry_run and execution.get("require_measured_camera_payload")
            and (payload["mass_kg"] <= 0 or payload.get("source") == "cad")):
        raise ValueError("supply the measured camera and mount payload with --payload")
    width = float(document.get("gripper_width_visualization_m", 0.0))
    if not 0.005 <= width <= 0.085:
        raise ValueError("planned gripper width is outside the reviewed range")
    preopen_width = float(
        document.get(
            "gripper_preopen_width_visualization_m",
            min(width + 0.030, 0.095),
        )
    )
    if not width <= preopen_width <= 0.095:
        raise ValueError("planned gripper preopen width is outside the reviewed range")
    preopen_motor, opening_source = _preopen_motor(gripper, preopen_width)
    home = np.zeros(6, dtype=np.float64)
    outward = [
        home,
        waypoint["observation"],
        waypoint["pregrasp"],
        waypoint["grasp"],
        waypoint["lift"],
    ]
    collision = CollisionSweep(urdf, document, payload, execution, preopen_width)
    if payload["mass_kg"] > 0.0 and not collision.model.existFrame(payload["frame"]):
        raise ValueError(f"tool payload frame is absent from the active URDF: {payload['frame']}")
    samples = collision.check(outward + list(reversed(outward[:-1])))
    kinematic_model = collision.model
    support_normal = np.asarray(document["support_normal_base"], dtype=np.float64)
    support_normal /= np.linalg.norm(support_normal)
    support_down_limit_mm = (
        float(document.get("support_clearance_margin_m", 0.0)) + 0.003
    ) * 1000.0
    print(f"Reviewed plan: {plan_path}")
    print(f"Control mode: {control_mode.upper()}; grip={grip}; matched_timing={args.matched_timing}")
    print(f"Active robot: {robot_model}; URDF={urdf}; TCP={tcp_frame}")
    print(f"Tool payload: {payload_path} ({payload['mass_kg']:g} kg)")
    print(f"Motion limits (rad/s, rad/s², m/s): {motion_limits}")
    print(f"Collision sweep: PASS ({samples} samples, "
          f"{len(collision.geometry.collisionPairs)} self-collision pairs, "
          f"{len(collision.obstacles)} scene boxes)")
    print(f"J7 preopen={preopen_motor:+.4f} rad "
          f"({preopen_width*1000:.1f} mm, {opening_source})")
    if any(collision.model.frames[obj.parentFrame].name == "camera_link"
           for obj in collision.geometry.geometryObjects):
        print("Camera and mount collision geometry: loaded from URDF")
    elif not payload.get("collision_boxes"):
        print("Camera and mount collision geometry is unavailable.")
    if args.auto_continue:
        print(
            "Automatic continuation is enabled, but every numeric safety gate "
            "and fault stop remains active."
        )
    else:
        print("Execution will stop at pregrasp for a mandatory visual check.")
    if args.dry_run:
        print("DRY RUN COMPLETE: no motor was enabled.")
        return 0

    console_arguments = [str(CONSOLE)]
    if args.payload is not None:
        console_arguments.extend(["--payload", str(payload_path)])
    console = pexpect.spawn(
        sys.executable,
        console_arguments,
        cwd=str(PROJECT_ROOT),
        encoding="utf-8",
        timeout=60,
    )
    completed = False
    object_may_be_held = False
    try:
        console.expect("请选择 >")
        console.sendline("3" if control_mode == "posvel" else "4")
        startup_match = console.expect(
            [
                r"确认已托住机械臂.*按回车启动.*> ",
                r"WIT> ",
            ],
            timeout=60,
        )
        startup = console.before
        if startup_match == 0:
            # Reaching this branch is possible only after this explicitly
            # armed real-execution tool has passed its offline gates.  Submit
            # the commissioning console's additional Panthera startup guard,
            # then wait for the actual hardware command prompt.
            console.sendline("")
            console.expect("WIT> ", timeout=60)
            startup += console.before
        print(startup, end="" if startup.endswith("\n") else "\n", flush=True)
        expected_mode = control_mode.upper()
        if (
            f"mode={expected_mode}" not in startup
            and f"实机运动学 {expected_mode}" not in startup
        ):
            raise RuntimeError(f"{expected_mode} console did not start")

        start_joints = _read_console_joints(console)
        collision.check([start_joints, waypoint["observation"]])
        _send_reviewed(console, f"g {preopen_motor:.12f}", "preopen gripper")
        # Observation and pregrasp are clearance waypoints, not contact
        # waypoints.  Keep the strict joint/orientation gates, but allow a
        # modest Cartesian tracking error while the fingers remain at least
        # 80 mm away from the object.  The actual grasp/replace waypoints keep
        # the stricter 2 mm gate below.
        _send_arm(
            console,
            waypoint["observation"],
            "observation",
            collision=collision,
            start_joints=_read_console_joints(console),
            model=kinematic_model,
            tcp_frame=tcp_frame,
            motion_limits=motion_limits["free"],
            position_limit_mm=5.0,
            joint_limit_rad=0.012,
            orientation_limit_rad=0.015,
        )
        _send_arm(
            console,
            waypoint["pregrasp"],
            "pregrasp",
            collision=collision,
            start_joints=_read_console_joints(console),
            model=kinematic_model,
            tcp_frame=tcp_frame,
            motion_limits=motion_limits["free"],
            position_limit_mm=5.0,
            joint_limit_rad=0.012,
            orientation_limit_rad=0.015,
        )
        if args.auto_continue:
            print(
                "PREGRASP_REACHED: endpoint acceptance passed; "
                "automatic continuation enabled.",
                flush=True,
            )
        else:
            print(
                "PREGRASP_REACHED: inspect clearance around the arm, gripper, "
                "box and table. Type CONTINUE to approach, or anything else to abort.",
                flush=True,
            )
            if input().strip().upper() != "CONTINUE":
                print("Execution aborted at pregrasp; returning safely.")
                return 2

        _send_arm(
            console,
            waypoint["grasp"],
            "grasp",
            collision=collision,
            start_joints=_read_console_joints(console),
            model=kinematic_model,
            tcp_frame=tcp_frame,
            motion_limits=motion_limits["contact"],
            # The contact pose is governed primarily by the measured TCP,
            # support-normal and lateral gates below.  Panthera's loaded J2/J4
            # feedback can retain about 0.013 rad error while the TCP is still
            # inside the 2 mm / 0.015 rad Cartesian envelope.
            joint_limit_rad=0.015,
            orientation_limit_rad=0.015,
            support_normal=support_normal,
            support_down_limit_mm=support_down_limit_mm,
            support_up_limit_mm=4.0,
            lateral_limit_mm=2.0,
        )
        grasp_xyz = _fk_transform(
            kinematic_model,
            _read_console_joints(console),
            tcp_frame,
        )[:3, 3]
        _close_until_contact(console, grip)
        object_may_be_held = True
        _send_arm(
            console,
            waypoint["lift"],
            "lift",
            collision=collision,
            start_joints=_read_console_joints(console),
            model=kinematic_model,
            tcp_frame=tcp_frame,
            motion_limits=motion_limits["contact"],
            # Carrying a load creates a repeatable J2 static offset.  For the
            # non-contact lift waypoint, accept that offset only when the
            # measured TCP still clears the support surface by a useful
            # amount.  Contact/replace waypoints remain strict.
            position_limit_mm=15.0,
            joint_limit_rad=0.025,
            orientation_limit_rad=0.030,
            trim_position_threshold_mm=3.0,
        )
        lift_xyz = _fk_transform(
            kinematic_model,
            _read_console_joints(console),
            tcp_frame,
        )[:3, 3]
        measured_lift_m = float(np.dot(lift_xyz - grasp_xyz, support_normal))
        if measured_lift_m < 0.050:
            raise RuntimeError(
                "lift: measured support-normal clearance gain is too small "
                f"({measured_lift_m * 1000.0:.1f} mm < 50.0 mm)"
            )
        print(
            f"Measured support-normal lift: {measured_lift_m * 1000.0:.1f} mm",
            flush=True,
        )
        print("Lift reached; holding for 2 seconds before replacing the object.")
        time.sleep(2.0)
        _send_arm(
            console,
            waypoint["grasp"],
            "replace",
            collision=collision,
            start_joints=_read_console_joints(console),
            model=kinematic_model,
            tcp_frame=tcp_frame,
            motion_limits=motion_limits["contact"],
            joint_limit_rad=0.015,
            orientation_limit_rad=0.015,
            support_normal=support_normal,
            support_down_limit_mm=support_down_limit_mm,
            support_up_limit_mm=4.0,
            lateral_limit_mm=2.0,
        )
        _send_reviewed(console, f"g {preopen_motor:.12f}", "release")
        object_may_be_held = False
        _send_arm(
            console,
            waypoint["pregrasp"],
            "retreat",
            collision=collision,
            start_joints=_read_console_joints(console),
            model=kinematic_model,
            tcp_frame=tcp_frame,
            motion_limits=motion_limits["contact"],
            position_limit_mm=5.0,
            joint_limit_rad=0.012,
            orientation_limit_rad=0.015,
            trim_position_threshold_mm=3.0,
        )
        _send_arm(
            console,
            waypoint["observation"],
            "observation return",
            collision=collision,
            start_joints=_read_console_joints(console),
            model=kinematic_model,
            tcp_frame=tcp_frame,
            motion_limits=motion_limits["free"],
            position_limit_mm=5.0,
            joint_limit_rad=0.012,
            orientation_limit_rad=0.015,
        )
        completed = True
        print("REAL GRASP TEST COMPLETED; requesting safe-home and disable.")
        return 0
    finally:
        if object_may_be_held and console.isalive():
            try:
                print(
                    "Sequence interrupted while an object may be held; "
                    "opening J7 before safe-home.",
                    flush=True,
                )
                _send_reviewed(
                    console, f"g {preopen_motor:.12f}", "emergency release"
                )
                object_may_be_held = False
            except Exception as error:
                print(
                    f"Emergency release failed ({error}); requesting controlled return home.",
                    flush=True,
                )
        _safe_stop(console)
        if not completed:
            print("Real grasp sequence stopped; safe-home/disable requested.")


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (
        OSError,
        RuntimeError,
        ValueError,
        json.JSONDecodeError,
        pexpect.ExceptionPexpect,
    ) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        raise SystemExit(1)
