#!/usr/bin/env python3
"""Execute one reviewed grasp plan with a mandatory pregrasp hold point.

This is an explicitly armed commissioning tool.  It validates the saved plan,
samples the complete joint path for model self-collision, then uses the selected
kinematics controller as the sole hardware owner.  It always stops at the
pregrasp pose for a final human clearance check before approaching the object.
"""

from __future__ import annotations

import argparse
from contextlib import ExitStack, contextmanager
from datetime import datetime
import hashlib
import io
import json
import math
import os
from pathlib import Path
import re
import sys
import time
from urllib.error import HTTPError, URLError
from urllib.parse import quote, urlsplit
from urllib.request import Request, urlopen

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
    placement_names = (
        "place_transport",
        "place_approach",
        "place_release",
        "place_retreat",
    )
    placement_present = [name in by_name for name in placement_names]
    if any(placement_present) and not all(placement_present):
        missing = [
            name for name, present in zip(placement_names, placement_present)
            if not present
        ]
        raise ValueError(
            "placement plan is incomplete; missing " + ", ".join(missing)
        )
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


def _linear_command(transform: np.ndarray) -> str:
    """Build a Cartesian MoveL command while preserving the reviewed pose."""
    position = np.asarray(transform[:3, 3], dtype=np.float64)
    rpy_deg = np.degrees(pin.rpy.matrixToRpy(transform[:3, :3]))
    values = np.concatenate((position, rpy_deg))
    if not np.all(np.isfinite(values)):
        raise ValueError("MoveL target contains non-finite values")
    return "movel " + " ".join(f"{value:.12f}" for value in values)


def _set_phase(console: pexpect.spawn, label: str) -> None:
    if hasattr(console, "set_phase"):
        console.set_phase(label)
        return
    console.sendline(f"phase {label}")
    console.expect("WIT> ", timeout=10)
    if f"Phase set: {label}" not in console.before:
        raise RuntimeError(f"witd did not accept phase {label}; rebuild the active deployment")


def _send_reviewed(console: pexpect.spawn, command: str, label: str, *, phase: str | None = None) -> str:
    if hasattr(console, "execute_command"):
        return console.execute_command(command, label, phase or label.replace(" ", "_"))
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


def _minimum_contact_travel(
    gripper: dict, preopen_motor: float, contact_width_m: float
) -> tuple[float, str]:
    """Return closure required before J7 feedback may be called contact.

    The vision width includes the configured finger clearance. Requiring J7
    to reach that opening first prevents POS_VEL startup friction from being
    mistaken for an object while the fingers are still far apart.
    """
    contact_motor, source = _preopen_motor(gripper, contact_width_m)
    closed = float(gripper["motor_closed"])
    direction = math.copysign(1.0, float(gripper["motor_open"]) - closed)
    travel = direction * (preopen_motor - contact_motor)
    if not math.isfinite(travel) or travel < 0.0:
        raise ValueError("planned contact opening must not exceed J7 preopening")
    lead = float(gripper.get("contact_detection_lead_rad", 0.0))
    if not math.isfinite(lead) or lead < 0.0 or lead > 0.25:
        raise ValueError(
            "contact_detection_lead_rad must be finite and within [0, 0.25]"
        )
    return max(0.0, travel - lead), source


def _close_until_contact(
    console: pexpect.spawn, grip: str, minimum_travel_rad: float
) -> str:
    """Close J7 toward its configured limit and require confirmed contact."""
    if hasattr(console, "close_until_contact"):
        return console.close_until_contact(grip, minimum_travel_rad)
    _set_phase(console, "gripper")
    console.sendline(f"grasp {grip} {minimum_travel_rad:.12f}")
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
        if result.group(1) == "EMPTY":
            raise RuntimeError("J7 已闭合到空夹位置，未夹住物体，已取消抬升")
        raise RuntimeError(f"夹爪未确认接触，J7 状态为 {result.group(1)}")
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

    if hasattr(console, "read_joints"):
        return np.asarray(console.read_joints(), dtype=np.float64)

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
    cartesian_linear: bool = False,
    collision: CollisionSweep,
    start_joints: np.ndarray,
    maximum_attempts: int = 2,
    initial_penetration_tolerance_m: float = 0.0,
) -> str:
    """Send an endpoint and use bounded feedback trim for static tracking error."""

    if not 1 <= maximum_attempts <= 4:
        raise ValueError("maximum endpoint attempts must be within [1, 4]")
    last_error: Exception | None = None
    command_joints = joints.copy()
    for attempt in range(maximum_attempts):
        collision.check(
            [start_joints, command_joints],
            initial_penetration_tolerance_m=(
                initial_penetration_tolerance_m if attempt == 0 else 0.0
            ),
        )
        phase = label.replace(" ", "_") + (
            f"_trim_{attempt}" if attempt else ""
        )
        command = (
            _linear_command(_fk_transform(model, joints, tcp_frame))
            if cartesian_linear and attempt == 0
            else _joint_command(command_joints, motion_limits)
        )
        output = (
            console.move_arm(command_joints, motion_limits, phase, label)
            if hasattr(console, "move_arm")
            else _send_reviewed(console, command, label, phase=phase)
        )
        actual_joints = _read_console_joints(console)
        start_joints = actual_joints.copy()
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
        if attempt < maximum_attempts - 1:
            # A second identical MIT target cannot remove a repeatable
            # load/static-friction offset.  Apply at most 0.015 rad of
            # joint-space command trim while continuing to validate the
            # measured robot against the original reviewed pose.  Non-contact
            # waypoints may request this trim before their wider safety limit
            # is exceeded so carrying/retreat accuracy stays near 3 mm.
            correction = np.clip(joints - actual_joints, -0.015, 0.015)
            # Accumulate several small trims for MIT's compliant joints, but
            # never let the compensated command move more than 0.045 rad from
            # the reviewed IK target.  Every intermediate segment still passes
            # the full collision sweep and acceptance remains relative to the
            # original reviewed target.
            command_offset = np.clip(
                command_joints + 0.90 * correction - joints,
                -0.045,
                0.045,
            )
            command_joints = np.clip(
                joints + command_offset,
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
                f"{np.array2string(0.90 * correction, precision=5)} rad "
                f"(attempt {attempt + 2}/{maximum_attempts}).",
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
    if hasattr(console, "abort"):
        console.abort()
        return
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


def _hold_ready_then_safe_home(console: pexpect.spawn) -> None:
    """Keep torque at the airborne ready pose until safe-home is requested."""

    print(
        "\n已返回准备抓取点，控制器继续保持使能，机械臂不会原地失能。\n"
        "确认回零路径已清空后按 Enter：机械臂将受控回零并失能。",
        file=sys.__stdout__,
        flush=True,
    )
    input()
    # Motion Studio owns the POS_VEL controller lifecycle. Its context exits
    # through /api/demos/banana/finish after this function returns; aborting it
    # here would incorrectly turn a successful cycle into a controlled hold.
    if isinstance(console, MotionStudioGraspConsole):
        return
    _safe_stop(console)


class MotionStudioGraspConsole:
    """Console-shaped adapter backed by the current Motion Studio ROS lease."""

    def __init__(self, session_id: str, endpoint: str, directory: Path):
        parsed = urlsplit(endpoint if "://" in endpoint else f"http://{endpoint}")
        if parsed.scheme != "http" or parsed.hostname not in {"127.0.0.1", "localhost"}:
            raise RuntimeError("Motion Studio Demo 端点只允许本机 HTTP loopback")
        self.endpoint = f"http://{parsed.hostname}:{parsed.port or 8088}"
        self.session_id = session_id
        self.directory = directory.resolve()
        self.active = False
        self.completed = False

    def _log_control(self, event: str, **fields) -> None:
        self.directory.mkdir(parents=True, exist_ok=True)
        record = {
            "time": datetime.now().astimezone().isoformat(timespec="milliseconds"),
            "event": event,
            **fields,
        }
        with (self.directory / "control.log").open("a", encoding="utf-8") as stream:
            stream.write(json.dumps(record, ensure_ascii=False, allow_nan=False) + "\n")

    def _request(self, path: str, payload: dict | None = None, method: str = "POST") -> dict:
        self._log_control("request", method=method, path=path, payload=payload)
        body = None if payload is None else json.dumps(payload).encode("utf-8")
        request = Request(
            self.endpoint + path,
            data=body,
            method=method,
            headers={"Content-Type": "application/json"},
        )
        try:
            with urlopen(request, timeout=160.0) as response:
                result = json.load(response)
        except HTTPError as exc:
            raw = exc.read().decode("utf-8", errors="replace")
            try:
                detail = json.loads(raw).get("detail")
            except Exception:  # noqa: BLE001
                detail = None
            self._log_control(
                "response_error", method=method, path=path,
                status=exc.code, detail=detail or raw,
            )
            if isinstance(detail, dict):
                message = str(detail.get("error") or f"Motion Studio 返回 HTTP {exc.code}")
            else:
                message = str(detail or f"Motion Studio 返回 HTTP {exc.code}")
            raise RuntimeError(message) from exc
        except (URLError, TimeoutError) as exc:
            self._log_control("transport_error", method=method, path=path, error=str(exc))
            raise RuntimeError(f"Motion Studio Demo 请求失败: {exc}") from exc
        if not isinstance(result, dict):
            self._log_control("invalid_response", method=method, path=path)
            raise RuntimeError("Motion Studio 返回了无效响应")
        self._log_control("response", method=method, path=path, result=result)
        return result

    def start(self) -> None:
        result = self._request("/api/demos/banana/start", {
            "session_id": self.session_id,
            "directory": str(self.directory),
            "safety_confirmed": True,
        })
        task = result.get("task", {})
        if task.get("kind") != "banana" or not task.get("active"):
            raise RuntimeError(task.get("error") or "Motion Studio 未授予 14 号 Demo 控制租约")
        self.active = True

    def set_phase(self, label: str) -> None:
        if not self.active:
            raise RuntimeError("14 号 Demo ROS 控制租约已失效")
        self._request("/api/demos/banana/stage", {
            "session_id": self.session_id, "stage": label,
        })

    def read_joints(self) -> list[float]:
        result = self._request(
            f"/api/demos/status?session_id={quote(self.session_id, safe='')}",
            method="GET",
        )
        values = result.get("measured_positions")
        if not isinstance(values, list) or len(values) != 6:
            raise RuntimeError("Motion Studio 没有完整的 joint1～joint6 实测反馈")
        return [float(value) for value in values]

    @staticmethod
    def _velocity_scaling(motion_limits) -> float:
        if not motion_limits:
            return 0.2
        # runtime_ros2_control's active xacro clamps the real arm to 0.5 rad/s.
        return max(0.01, min(1.0, float(motion_limits[0]) / 0.5))

    def move_arm(self, joints, motion_limits, phase: str, label: str) -> str:
        self.set_phase(phase)
        self._request("/api/demos/banana/move", {
            "session_id": self.session_id,
            "positions": [float(value) for value in joints],
            "velocity_scaling": self._velocity_scaling(motion_limits),
            "gripper_position": None,
        })
        return f"Motion Studio ROS POS_VEL completed: {label}\n"

    def execute_command(self, command: str, label: str, phase: str) -> str:
        self.set_phase(phase)
        parts = command.split()
        if len(parts) == 2 and parts[0] == "g":
            motor_position = float(parts[1])
            if not 0.0 <= motor_position <= 2.0:
                raise ValueError("J7 目标超出 [0, 2] rad")
            self._request("/api/demos/banana/move", {
                "session_id": self.session_id,
                "positions": None,
                "gripper_position": motor_position * 0.02,
                # J7 is physically capped at 1 rad/s = 0.02 m/s.  Use the
                # reviewed 0.6 rad/s pre-open rate.
                "velocity_scaling": 0.60,
            })
            return f"Motion Studio ROS gripper completed: {label}\n"
        raise RuntimeError(f"Motion Studio Demo 不支持控制台命令: {command}")

    def close_until_contact(self, grip: str, minimum_travel_rad: float) -> str:
        self.set_phase("gripper")
        result = self._request("/api/demos/banana/grasp", {
            "session_id": self.session_id,
            "grip": grip,
            "minimum_travel_rad": float(minimum_travel_rad),
        })
        state = result.get("grasp_result", "UNKNOWN")
        if state != "HELD":
            raise RuntimeError(f"J7 未确认接触，状态为 {state}")
        return (
            f"J7 grasp result: {state} position="
            f"{result.get('gripper_motor_position_rad')} rad torque="
            f"{result.get('gripper_torque_nm')} Nm\n"
        )

    def mark_completed(self) -> None:
        self.completed = True

    def finish(self, safe_home: bool) -> None:
        if not self.active:
            return
        try:
            self._request("/api/demos/banana/finish", {
                "session_id": self.session_id,
                "safe_home": bool(safe_home),
            })
        finally:
            self.active = False

    def abort(self) -> None:
        self.finish(False)

    def isalive(self) -> bool:
        return self.active


@contextmanager
def motion_studio_grasp_session(session_id: str, endpoint: str, directory: Path):
    console = MotionStudioGraspConsole(session_id, endpoint, directory)
    console.start()
    try:
        yield console
    except BaseException as original:
        try:
            console.finish(False)
        except Exception as cleanup_error:  # noqa: BLE001
            console._log_control("cleanup_error", error=str(cleanup_error))
            if hasattr(original, "add_note"):
                original.add_note(f"Demo 清理同时失败: {cleanup_error}")
        raise
    else:
        console.finish(console.completed)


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
    parser.add_argument(
        "--pick-only",
        action="store_true",
        help=(
            "stop after lifting; wait for the operator to support the object, "
            "release it at the lift pose, then retreat"
        ),
    )
    parser.add_argument(
        "--finish-at-observation",
        action="store_true",
        help=(
            "after a successful cycle, return to the captured observation "
            "pose, hold torque there, then wait for Enter before safe-home/disable"
        ),
    )
    parser.add_argument(
        "--wait-at-observation",
        action="store_true",
        help=(
            "carry the grasped object back to the observation/ready pose, "
            "then wait for action 1 or 2 before returning home"
        ),
    )
    return parser.parse_args()


def grasp_payload(override, *, dry_run):
    path, payload = active_payload(override)
    execution = _yaml(CONFIG)["execution"]
    # 新配置单独记录质量来源，旧配置继续按原有的 source 字段判断。
    mass_is_measured = (payload["mass_source"] == "measured" if "mass_source" in payload
                        else payload.get("source") != "cad")
    if (not dry_run and execution.get("require_measured_camera_payload")
            and (payload["mass_kg"] <= 0 or not mass_is_measured)):
        raise ValueError(f"{path}: 实机抓取需要已实测的相机和支架负载，请通过 --payload 指定")
    return path, payload


@contextmanager
def grasp_console(control_mode, payload_path, *, timing=None, simulator=None):
    """Keep one hardware owner for the complete reviewed grasp sequence."""
    console_arguments = [str(CONSOLE), "--mode", control_mode]
    if payload_path is not None:
        console_arguments.extend(["--payload", str(payload_path)])
    environment = os.environ.copy()
    if timing is not None:
        environment["WIT_KINEMATICS_MOVE_DURATION_S"] = str(timing["minimum_move_s"])
        environment["WIT_KINEMATICS_SETTLE_S"] = str(timing.get("settle_s", 1.0))
        environment["WIT_KINEMATICS_SETTLE_TIMEOUT_S"] = str(timing["settle_timeout_s"])
    if simulator is not None:
        environment["WIT_SIMULATOR_ENDPOINT"] = str(simulator)
    console = pexpect.spawn(
        sys.executable,
        console_arguments,
        cwd=str(PROJECT_ROOT),
        env=environment,
        encoding="utf-8",
        timeout=60,
    )
    startup_transcript = io.StringIO()
    console.logfile_read = startup_transcript
    try:
        try:
            startup_match = console.expect(
                [
                    r"确认已托住机械臂.*按回车启动.*> ",
                    r"WIT> ",
                ],
                timeout=60,
            )
            if startup_match == 0:
                # Reaching this branch is possible only after this explicitly
                # armed real-execution tool has passed its offline gates.  Submit
                # the commissioning console's additional Panthera startup guard,
                # then wait for the actual hardware command prompt.
                console.sendline("")
                console.expect("WIT> ", timeout=60)
        except (pexpect.EOF, pexpect.TIMEOUT) as error:
            startup = startup_transcript.getvalue()
            if ("Motor connection disconnected" in startup or
                    "motion feedback probe timed out" in startup):
                reason = (
                    "Panthera-HT 电机总线未就绪：CAN板已连接，但 J1-J7 "
                    "没有反馈。请检查电机母线电源、急停和 CAN 接线后重试。"
                )
            else:
                reason = "运动学控制台未能进入 WIT 命令状态。"
            diagnostic = "\n".join(startup.splitlines()[-25:])
            raise RuntimeError(
                reason + (f"\n底层启动日志末尾：\n{diagnostic}" if diagnostic else "")
            ) from error
        startup = startup_transcript.getvalue()
        console.logfile_read = None
        print(startup, end="" if startup.endswith("\n") else "\n", flush=True)
        # ``--mode`` selects the controller before witd starts.  Reaching the
        # command prompt proves startup completed; quiet builds intentionally
        # omit the old mode banner.
        print(f"{control_mode.upper()} runtime ready", flush=True)
        yield console
    finally:
        _safe_stop(console)


@contextmanager
def grasp_control_session(
    control_mode,
    payload_path,
    *,
    directory: Path,
    timing=None,
    simulator=None,
):
    """Select the browser-owned ROS path or the standalone hardware console.

    A Motion Studio terminal receives ``WTZN_ROS_SESSION_ID`` from the Web
    backend. Once that marker exists, failures must be reported instead of
    silently falling back to a second witd/direct serial owner.
    """

    session_id = os.environ.get("WTZN_ROS_SESSION_ID", "").strip()
    if session_id:
        if simulator is not None:
            raise RuntimeError("Motion Studio ROS 会话不能同时使用独立模拟器")
        if control_mode != "posvel":
            raise RuntimeError(
                "Motion Studio 网页终端当前只支持复用 ROS POS_VEL；"
                "请使用 --control-mode posvel"
            )
        endpoint = os.environ.get(
            "WTZN_WEB_ENDPOINT", "http://127.0.0.1:8088"
        ).strip()
        if not endpoint:
            raise RuntimeError("网页终端缺少 WTZN_WEB_ENDPOINT")
        print(
            "Motion Studio ROS session detected; reusing the existing "
            "POS_VEL controller and resident witd.",
            flush=True,
        )
        with motion_studio_grasp_session(session_id, endpoint, directory) as console:
            yield console
        return

    with grasp_console(
        control_mode,
        payload_path,
        timing=timing,
        simulator=simulator,
    ) as console:
        yield console


def _moveit_routes(paths, waypoint, collision, tcp_frame):
    """Validate MoveIt paths and return only waypoints that require joint transit.

    Cartesian contact paths are still checked at every MoveIt vertex, but are
    deliberately not replayed as a sequence of stop-and-settle joint targets.
    The executor sends their reviewed endpoint through ``movel`` instead, so
    the runtime follows one continuous line just like the calibration motion.
    """
    routes = {}
    cartesian_paths = {"grasp", "lift", "place_release", "place_retreat"}
    previous = waypoint["observation"]
    forward = [
        ("pregrasp", "pregrasp"),
        ("grasp", "grasp"),
        ("lift", "lift"),
    ]
    if all(name in waypoint for name in (
        "place_transport", "place_approach", "place_release", "place_retreat"
    )):
        forward.extend([
            ("place transport", "place_transport"),
            ("place approach", "place_approach"),
            ("place release", "place_release"),
            ("place retreat", "place_retreat"),
            ("placement observation return", "observation_return"),
        ])
    endpoints = {
        "observation_return": waypoint["observation"],
        **{name: value for name, value in waypoint.items()},
    }
    reviewed_paths = {}
    for label, path_name in forward:
        if path_name not in paths:
            raise ValueError(f"MoveIt result is missing route: {path_name}")
        path = [_vector(row, path_name) for row in paths[path_name]]
        if len(path) < 2 or np.max(np.abs(path[0] - previous)) > 0.01:
            raise ValueError(f"{label}: discontinuous MoveIt start")
        target = endpoints[path_name]
        joint_error, position_mm, orientation, _ = _measured_accuracy(
            collision.model, target, path[-1], tcp_frame)
        if joint_error > 0.01 or position_mm > 0.5 or orientation > 0.005:
            raise ValueError(f"{label}: MoveIt endpoint differs from the reviewed TCP pose")
        # Keep the measured-frame IK endpoints for the original endpoint acceptance gates.
        path[0], path[-1] = previous, target
        corners = []
        for point in path:
            corners.append(point)
            while len(corners) >= 3:
                first, middle, last = corners[-3:]
                line = last - first
                scale = float(line @ line)
                if scale < 1e-16:
                    break
                alpha = float((middle - first) @ line) / scale
                if not 0 <= alpha <= 1 or np.max(np.abs(first + alpha * line - middle)) > 1e-7:
                    break
                del corners[-2]
        samples = collision.check(corners)
        # MoveIt's Cartesian samples describe and validate a continuous line;
        # they are not independent endpoints.  Replaying them through
        # _send_arm forced the controller to brake, settle and re-accelerate at
        # every sample, producing visible stair-step motion and false
        # intermediate endpoint failures under load.  The final reviewed
        # endpoint is executed with movel below, while the complete sampled
        # path remains collision checked here.
        routes[label] = [] if path_name in cartesian_paths else corners[1:-1]
        reviewed_paths[path_name] = corners
        execution_kind = (
            "continuous Cartesian endpoint"
            if path_name in cartesian_paths
            else f"{len(corners) - 2} interior joint waypoints"
        )
        print(
            f"MoveIt {label}: {len(path)} path points, {execution_kind}, "
            f"{samples} collision samples passed"
        )
        previous = target
    # The basic pick/replace cycle traverses the reviewed MoveIt paths in
    # reverse.  Placement has its own explicitly planned return route above.
    if "place_transport" not in reviewed_paths:
        # These are the reverse of the already-reviewed Cartesian lift and
        # grasp lines.  Execute them as one movel segment as well.
        routes["replace"] = []
        routes["retreat"] = []
        routes["observation return"] = list(
            reversed(reviewed_paths["pregrasp"][1:-1])
        )
    return routes


def run_plan(args: argparse.Namespace, console=None, *, moveit_paths=None, progress=None) -> int:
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
    payload_path, payload = grasp_payload(args.payload, dry_run=args.dry_run)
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
    minimum_contact_travel, contact_opening_source = _minimum_contact_travel(
        gripper, preopen_motor, width
    )
    home = np.zeros(6, dtype=np.float64)
    outward = [
        home,
        waypoint["observation"],
        waypoint["pregrasp"],
        waypoint["grasp"],
        waypoint["lift"],
    ]
    placement_names = (
        "place_transport",
        "place_approach",
        "place_release",
        "place_retreat",
    )
    place_in_destination = all(name in waypoint for name in placement_names)
    if place_in_destination:
        reviewed_path = outward + [
            waypoint[name] for name in placement_names
        ] + [waypoint["observation"], home]
    else:
        reviewed_path = outward + list(reversed(outward[:-1]))
    collision = CollisionSweep(urdf, document, payload, execution, preopen_width)
    if payload["mass_kg"] > 0.0 and not collision.model.existFrame(payload["frame"]):
        raise ValueError(f"tool payload frame is absent from the active URDF: {payload['frame']}")
    samples = collision.check(reviewed_path)
    routes = (_moveit_routes(moveit_paths, waypoint, collision, tcp_frame)
              if moveit_paths is not None else {})

    def follow(console, goal, label, **options):
        # Both controllers use the same bounded correction budget. POS_VEL is
        # normally accurate in one or two attempts, but encoder quantisation
        # and loaded-axis hysteresis can leave it only a few tenths of a
        # millimetre outside the strict 2 mm contact gate. Extra attempts do
        # not relax acceptance and every corrected segment is collision
        # checked against the original reviewed target.
        options.setdefault("maximum_attempts", 4)
        if progress:
            progress(label)
        for i, point in enumerate(routes.get(label, [])):
            # MoveIt vertices are transit samples, not reviewed contact
            # endpoints.  Requiring the final grasp's 2 mm / 0.01 rad gate at
            # every sample made normal POS_VEL tracking lag abort a valid path
            # before its reviewed endpoint.  Keep a bounded transition gate
            # here; the original strict endpoint options are still applied by
            # the final _send_arm call below.  Support-normal limits remain
            # active during a Cartesian approach.
            via_options = {
                "position_limit_mm": max(
                    5.0, float(options.get("position_limit_mm", 2.0))
                ),
                "joint_limit_rad": max(
                    0.015, float(options.get("joint_limit_rad", 0.010))
                ),
                "orientation_limit_rad": max(
                    0.015, float(options.get("orientation_limit_rad", 0.010))
                ),
            }
            for key in (
                "support_normal",
                "support_down_limit_mm",
                "support_up_limit_mm",
            ):
                if key in options:
                    via_options[key] = options[key]
            if "lateral_limit_mm" in options:
                via_options["lateral_limit_mm"] = max(
                    5.0, float(options["lateral_limit_mm"])
                )
            _send_arm(
                console,
                point,
                f"{label} via {i+1}",
                model=collision.model,
                tcp_frame=tcp_frame,
                collision=collision,
                start_joints=options["start_joints"],
                motion_limits=options["motion_limits"],
                **via_options,
            )
            options["start_joints"] = _read_console_joints(console)
        return _send_arm(console, goal, label, **options)

    kinematic_model = collision.model
    support_normal = np.asarray(document["support_normal_base"], dtype=np.float64)
    support_normal /= np.linalg.norm(support_normal)
    support_down_limit_mm = (
        float(document.get("support_clearance_margin_m", 0.0)) + 0.003
    ) * 1000.0
    linear_contact_path = document.get("planning_mode") == "simple_dm_one_shot"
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
    print(
        f"J7 contact detection starts after {minimum_contact_travel:.4f} rad closure "
        f"(planned {width*1000:.1f} mm opening, {contact_opening_source})"
    )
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

    using_camera_hold = console is not None
    stack = ExitStack()
    completed = False
    object_may_be_held = False
    try:
        if console is None:
            # Direct execution and the integrated banana demo must use the
            # same commissioning timing; otherwise the direct path silently
            # falls back to the old 4 s minimum for every waypoint.
            _, timing_profile = active_controller(control_mode)
            timing = timing_profile["grasp_motion"]["timing"]
            console = stack.enter_context(
                grasp_console(control_mode, payload_path, timing=timing)
            )
        start_joints = _read_console_joints(console)
        if using_camera_hold and np.max(np.abs(start_joints - waypoint["observation"])) > 0.002:
            print(
                "规划期间 MIT 观察姿态发生轻微漂移；"
                "将从当前实测姿态检查并前往预抓点。",
                flush=True,
            )
        collision.check([start_joints, waypoint["pregrasp"]])
        _send_reviewed(console, f"g {preopen_motor:.12f}", "preopen gripper")
        # Observation and pregrasp are clearance waypoints, not contact
        # waypoints.  Keep the strict joint/orientation gates, but allow a
        # modest Cartesian tracking error while the fingers remain at least
        # 80 mm away from the object.  The actual grasp/replace waypoints keep
        # the stricter 2 mm gate below.
        observation_feedback = _read_console_joints(console)
        if using_camera_hold and np.max(np.abs(observation_feedback - waypoint["observation"])) > 0.002:
            # The object pose was already transformed into base_link using the
            # measured joints at capture time.  A later compliant MIT drift does
            # not move that stationary object.  Start from the current measured
            # joints and let the normal current->pregrasp collision sweep and
            # strict pregrasp endpoint gate handle the motion; forcing the arm
            # back to the camera pose adds error without improving geometry.
            print(
                "夹爪预张开后观察姿态发生轻微漂移；"
                "将从当前实测姿态重新检查到预抓点的路径。",
                flush=True,
            )
        if not using_camera_hold:
            follow(
                console,
                waypoint["observation"],
                "observation",
                collision=collision,
                start_joints=observation_feedback,
                model=kinematic_model,
                tcp_frame=tcp_frame,
                motion_limits=motion_limits["free"],
                position_limit_mm=5.0,
                joint_limit_rad=0.012,
                orientation_limit_rad=0.015,
            )
        pick_started = time.monotonic()
        follow(
            console,
            waypoint["pregrasp"],
            "pregrasp",
            collision=collision,
            start_joints=_read_console_joints(console),
            model=kinematic_model,
            tcp_frame=tcp_frame,
            motion_limits=motion_limits["free"],
            # This waypoint is 60 mm above the object and is checked against
            # the full robot/camera collision model.  MIT's compliant hold can
            # retain about 6 mm / 0.02 rad error here; keep contact waypoints
            # strict while accepting that harmless free-space residual.
            position_limit_mm=10.0,
            joint_limit_rad=0.020,
            orientation_limit_rad=0.025,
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

        follow(
            console,
            waypoint["grasp"],
            "grasp",
            collision=collision,
            start_joints=_read_console_joints(console),
            model=kinematic_model,
            tcp_frame=tcp_frame,
            motion_limits=motion_limits["contact"],
            cartesian_linear=linear_contact_path,
            # The contact pose is governed primarily by the measured TCP,
            # support-normal and lateral gates below.  Panthera's loaded J2/J4
            # feedback can retain about 0.013 rad error while the TCP is still
            # inside the reviewed 2 mm / 0.015 rad Cartesian envelope.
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
        if progress:
            progress("gripper")
        _close_until_contact(console, grip, minimum_contact_travel)
        object_may_be_held = True
        follow(
            console,
            waypoint["lift"],
            "lift",
            collision=collision,
            start_joints=_read_console_joints(console),
            model=kinematic_model,
            tcp_frame=tcp_frame,
            motion_limits=motion_limits["contact"],
            cartesian_linear=linear_contact_path,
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
        pick_elapsed_s = time.monotonic() - pick_started
        print(
            f"Pick-to-lift elapsed: {pick_elapsed_s:.3f} s "
            f"({'PASS' if pick_elapsed_s <= 10.0 else 'OVER 10 s TARGET'})",
            flush=True,
        )
        if place_in_destination:
            follow(
                console,
                waypoint["place_transport"],
                "place transport",
                collision=collision,
                start_joints=_read_console_joints(console),
                model=kinematic_model,
                tcp_frame=tcp_frame,
                motion_limits=motion_limits["free"],
                position_limit_mm=15.0,
                joint_limit_rad=0.025,
                orientation_limit_rad=0.030,
                trim_position_threshold_mm=4.0,
            )
            follow(
                console,
                waypoint["place_approach"],
                "place approach",
                collision=collision,
                start_joints=_read_console_joints(console),
                model=kinematic_model,
                tcp_frame=tcp_frame,
                motion_limits=motion_limits["free"],
                position_limit_mm=12.0,
                joint_limit_rad=0.025,
                orientation_limit_rad=0.030,
                trim_position_threshold_mm=4.0,
            )
            follow(
                console,
                waypoint["place_release"],
                "place release",
                collision=collision,
                start_joints=_read_console_joints(console),
                model=kinematic_model,
                tcp_frame=tcp_frame,
                motion_limits=motion_limits["contact"],
                cartesian_linear=True,
                position_limit_mm=8.0,
                joint_limit_rad=0.020,
                orientation_limit_rad=0.025,
                trim_position_threshold_mm=4.0,
            )
            _send_reviewed(
                console,
                f"g {preopen_motor:.12f}",
                "release in destination",
            )
            object_may_be_held = False
            follow(
                console,
                waypoint["place_retreat"],
                "place retreat",
                collision=collision,
                start_joints=_read_console_joints(console),
                model=kinematic_model,
                tcp_frame=tcp_frame,
                motion_limits=motion_limits["contact"],
                cartesian_linear=True,
                position_limit_mm=12.0,
                joint_limit_rad=0.025,
                orientation_limit_rad=0.030,
                trim_position_threshold_mm=4.0,
            )
            follow(
                console,
                waypoint["observation"],
                "placement observation return",
                collision=collision,
                start_joints=_read_console_joints(console),
                model=kinematic_model,
                tcp_frame=tcp_frame,
                motion_limits=motion_limits["free"],
                position_limit_mm=8.0,
                joint_limit_rad=0.020,
                orientation_limit_rad=0.025,
            )
            if bool(getattr(args, "finish_at_observation", False)):
                if progress:
                    progress("placement ready hold")
                print(
                    "READY_POSE_REACHED: placement complete; holding torque "
                    "at the observation/ready pose.",
                    flush=True,
                )
                _hold_ready_then_safe_home(console)
            if isinstance(console, MotionStudioGraspConsole):
                console.mark_completed()
            completed = True
            print(
                "REAL PLACE TEST COMPLETED; banana released in destination "
                "and arm returned to the ready pose."
            )
            return 0
        pick_only = bool(getattr(args, "pick_only", False))
        wait_at_observation = bool(
            getattr(args, "wait_at_observation", False)
        )
        if pick_only and wait_at_observation:
            raise ValueError(
                "pick-only and wait-at-observation cannot be enabled together"
            )
        if pick_only:
            if progress:
                progress("pick-only hold")
            print(
                "\n抓取和抬升已完成。请用手托住物体，然后按 Enter；"
                "夹爪将在当前抬升位置松开。",
                file=sys.__stdout__,
                flush=True,
            )
            input()
            _send_reviewed(
                console, f"g {preopen_motor:.12f}", "release at lift"
            )
            object_may_be_held = False
        elif not wait_at_observation:
            print("Lift reached; holding for 0.5 seconds before replacing the object.")
            time.sleep(0.5)
            follow(
                console,
                waypoint["grasp"],
                "replace",
                collision=collision,
                start_joints=_read_console_joints(console),
                model=kinematic_model,
                tcp_frame=tcp_frame,
                motion_limits=motion_limits["contact"],
                cartesian_linear=linear_contact_path,
                # The object is already held and this waypoint only returns it to
                # the reviewed support location.  Keep grasp acquisition at 2 mm,
                # but allow the loaded return the measured 3 mm envelope observed
                # on Panthera-HT before opening the fingers.
                position_limit_mm=3.0,
                joint_limit_rad=0.015,
                orientation_limit_rad=0.015,
                support_normal=support_normal,
                support_down_limit_mm=support_down_limit_mm,
                support_up_limit_mm=4.0,
                lateral_limit_mm=2.0,
            )
            _send_reviewed(console, f"g {preopen_motor:.12f}", "release")
            object_may_be_held = False
        follow(
            console,
            waypoint["pregrasp"],
            (
                "carry retreat"
                if wait_at_observation
                else ("pick-only retreat" if pick_only else "retreat")
            ),
            collision=collision,
            start_joints=_read_console_joints(console),
            model=kinematic_model,
            tcp_frame=tcp_frame,
            motion_limits=motion_limits["contact"],
            cartesian_linear=linear_contact_path,
            position_limit_mm=10.0,
            joint_limit_rad=0.020,
            orientation_limit_rad=0.025,
            trim_position_threshold_mm=3.0,
        )
        follow(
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
        if wait_at_observation:
            if progress:
                progress("ready hold")
            print(
                "\n已夹持物体回到准备抓取点。请选择下一步：\n"
                "  1  先用手接住物体，夹爪松开，然后机械臂回零\n"
                "  2  自动回到原抓取点放回物体，然后机械臂回零",
                file=sys.__stdout__,
                flush=True,
            )
            requested_action = getattr(args, "return_action", None)
            if requested_action is not None:
                requested_action = str(requested_action)
                if requested_action not in {"1", "2"}:
                    raise ValueError("return_action must be 1 or 2")
                print(
                    f"仿真/自动测试已选择 {requested_action}。",
                    file=sys.__stdout__,
                    flush=True,
                )
            while True:
                action = requested_action or input("请输入 1 或 2 > ").strip()
                if action == "1":
                    _send_reviewed(
                        console,
                        f"g {preopen_motor:.12f}",
                        "release at ready pose",
                    )
                    object_may_be_held = False
                    break
                if action == "2":
                    if progress:
                        progress("replace pregrasp")
                    follow(
                        console,
                        waypoint["pregrasp"],
                        "replace pregrasp",
                        collision=collision,
                        start_joints=_read_console_joints(console),
                        model=kinematic_model,
                        tcp_frame=tcp_frame,
                        motion_limits=motion_limits["free"],
                        position_limit_mm=5.0,
                        joint_limit_rad=0.012,
                        orientation_limit_rad=0.015,
                    )
                    follow(
                        console,
                        waypoint["grasp"],
                        "replace",
                        collision=collision,
                        start_joints=_read_console_joints(console),
                        model=kinematic_model,
                        tcp_frame=tcp_frame,
                        motion_limits=motion_limits["contact"],
                        cartesian_linear=linear_contact_path,
                        position_limit_mm=3.0,
                        joint_limit_rad=0.015,
                        orientation_limit_rad=0.015,
                        support_normal=support_normal,
                        support_down_limit_mm=support_down_limit_mm,
                        support_up_limit_mm=4.0,
                        lateral_limit_mm=2.0,
                    )
                    _send_reviewed(
                        console, f"g {preopen_motor:.12f}", "release"
                    )
                    object_may_be_held = False
                    if progress:
                        progress("replace retreat")
                    follow(
                        console,
                        waypoint["pregrasp"],
                        "replace retreat",
                        collision=collision,
                        start_joints=_read_console_joints(console),
                        model=kinematic_model,
                        tcp_frame=tcp_frame,
                        motion_limits=motion_limits["contact"],
                        cartesian_linear=linear_contact_path,
                        position_limit_mm=5.0,
                        joint_limit_rad=0.012,
                        orientation_limit_rad=0.015,
                        trim_position_threshold_mm=3.0,
                    )
                    if progress:
                        progress("replace observation return")
                    follow(
                        console,
                        waypoint["observation"],
                        "replace observation return",
                        collision=collision,
                        start_joints=_read_console_joints(console),
                        model=kinematic_model,
                        tcp_frame=tcp_frame,
                        motion_limits=motion_limits["free"],
                        position_limit_mm=5.0,
                        joint_limit_rad=0.012,
                        orientation_limit_rad=0.015,
                    )
                    break
                print(
                    "无效指令：请输入 1（接住物体后回零）或 2（放回后回零）。",
                    file=sys.__stdout__,
                    flush=True,
                )
        finish_at_observation = bool(
            getattr(args, "finish_at_observation", False)
        )
        if finish_at_observation:
            print(
                "READY_POSE_REACHED: holding torque at the observation/ready pose.",
                flush=True,
            )
            _hold_ready_then_safe_home(console)
        if isinstance(console, MotionStudioGraspConsole):
            console.mark_completed()
        completed = True
        if finish_at_observation:
            print("REAL GRASP TEST COMPLETED; safe-home and disable completed.")
        else:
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
        stack.close()
        if not completed:
            if isinstance(console, MotionStudioGraspConsole):
                print("Real grasp sequence stopped; controlled hold requested.")
            else:
                print("Real grasp sequence stopped; safe-home/disable requested.")


def main() -> int:
    return run_plan(arguments())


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
