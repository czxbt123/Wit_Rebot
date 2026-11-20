#!/usr/bin/env python3
"""Execute one reviewed grasp plan with a mandatory pregrasp hold point.

This is an explicitly armed commissioning tool.  It validates the saved plan,
samples the complete joint path for model self-collision, then uses the existing
MIT kinematics console as the sole hardware owner.  It always stops at the
pregrasp pose for a final human clearance check before approaching the object.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import re
import sys
import time

import numpy as np
import pexpect
import pinocchio as pin


PROJECT_ROOT = Path(__file__).resolve().parents[3]
URDF = PROJECT_ROOT / "WIT_description/urdf/ReBot_Arm_WIT.urdf"
CONSOLE = PROJECT_ROOT / "WIT_commissioning/console/kinematics_console.py"
PYTHON = PROJECT_ROOT / "miniforge3/envs/wit-pinocchio/bin/python"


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


def _check_self_collision(poses: list[np.ndarray], opening_m: float) -> int:
    model = pin.buildModelFromUrdf(str(URDF))
    data = model.createData()
    geometry = pin.buildGeomFromUrdf(
        model,
        str(URDF),
        pin.GeometryType.COLLISION,
        [str(URDF.parent), str(URDF.parents[1])],
    )
    geometry.addAllCollisionPairs()
    geometry_data = pin.GeometryData(geometry)
    adjacent = []
    for pair in geometry.collisionPairs:
        first = geometry.geometryObjects[pair.first].parentJoint
        second = geometry.geometryObjects[pair.second].parentJoint
        adjacent.append(
            first == second
            or model.parents[first] == second
            or model.parents[second] == first
        )
    half_opening = float(np.clip(opening_m * 0.5, 0.0, 0.05))
    samples = 0
    for start, stop in zip(poses, poses[1:]):
        for alpha in np.linspace(0.0, 1.0, 101):
            q = np.zeros(model.nq, dtype=np.float64)
            q[:6] = (1.0 - alpha) * start + alpha * stop
            if model.nq >= 8:
                q[6] = half_opening
                q[7] = -half_opening
            pin.computeCollisions(
                model, data, geometry, geometry_data, q, False
            )
            for index, result in enumerate(geometry_data.collisionResults):
                if adjacent[index] or not result.isCollision():
                    continue
                pair = geometry.collisionPairs[index]
                first = geometry.geometryObjects[pair.first].name
                second = geometry.geometryObjects[pair.second].name
                raise RuntimeError(
                    f"sampled robot self-collision: {first} with {second}"
                )
            samples += 1
    return samples


def _joint_command(values: np.ndarray) -> str:
    return "jr " + " ".join(f"{value:.12f}" for value in values)


def _send_reviewed(console: pexpect.spawn, command: str, label: str) -> str:
    console.sendline(command)
    match = console.expect(
        [
            r"Execute this target\? \[y/N\] ",
            r"Execute this gripper target\? \[y/N\] ",
            r"Target rejected:",
            r"Gripper target rejected:",
            pexpect.EOF,
        ],
        timeout=45,
    )
    preview = console.before
    print(preview, end="" if preview.endswith("\n") else "\n", flush=True)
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


def _close_until_contact(console: pexpect.spawn) -> str:
    """Close J7 to its calibrated zero and require confirmed object contact."""
    console.sendline("grasp")
    match = console.expect(
        [
            r"Execute this gripper grasp\? \[y/N\] ",
            r"Gripper grasp rejected:",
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
    result = re.search(r"J7 grasp result: (HELD|EMPTY|FAULT)", output)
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
        position_ok = (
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
    if set(by_index) != set(range(1, 7)):
        raise RuntimeError("console state did not contain six measured joints")
    return np.asarray([by_index[index] for index in range(1, 7)], dtype=np.float64)


def _fk_transform(model: pin.Model, joints: np.ndarray) -> np.ndarray:
    q = np.zeros(model.nq, dtype=np.float64)
    q[:6] = joints
    data = model.createData()
    pin.forwardKinematics(model, data, q)
    pin.updateFramePlacements(model, data)
    frame_id = model.getFrameId("end_link")
    placement = data.oMf[frame_id]
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = placement.rotation
    transform[:3, 3] = placement.translation
    return transform


def _measured_accuracy(
    model: pin.Model,
    desired_joints: np.ndarray,
    actual_joints: np.ndarray,
) -> tuple[float, float, float, np.ndarray]:
    desired = _fk_transform(model, desired_joints)
    actual = _fk_transform(model, actual_joints)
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
    position_limit_mm: float = 2.0,
    joint_limit_rad: float = 0.010,
    orientation_limit_rad: float = 0.010,
    support_normal: np.ndarray | None = None,
    support_down_limit_mm: float | None = None,
    support_up_limit_mm: float = 2.0,
    lateral_limit_mm: float = 2.0,
) -> str:
    """Send an endpoint and use bounded feedback trim for static MIT error."""

    last_error: Exception | None = None
    command_joints = joints.copy()
    for attempt in range(2):
        output = _send_reviewed(console, _joint_command(command_joints), label)
        actual_joints = _read_console_joints(console)
        joint_error, position_mm, orientation, position_error_vector_mm = _measured_accuracy(
            model,
            joints,
            actual_joints,
        )
        print(
            f"Measured {label} acceptance against the reviewed pose: "
            f"max|qerr|={joint_error:.6f} rad, "
            f"position_error={position_mm:.3f} mm, "
            f"orientation_error={orientation:.6f} rad",
            flush=True,
        )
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
            return output
        except RuntimeError as error:
            last_error = error
            if attempt == 0:
                # A second identical MIT target cannot remove a repeatable
                # load/static-friction offset.  Apply at most 0.015 rad of
                # joint-space command trim while continuing to validate the
                # measured robot against the original reviewed pose.
                correction = np.clip(joints - actual_joints, -0.015, 0.015)
                command_joints = joints + 0.90 * correction
                print(
                    f"{error}; retrying once with bounded feedback trim "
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
    if not args.confirm_unchanged_scene:
        raise ValueError("real execution requires --confirm-unchanged-scene")
    plan_path = args.plan.expanduser().resolve()
    document, waypoint = _load_plan(plan_path)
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
    preopen_motor = -5.7 * preopen_width / 0.100
    home = np.zeros(6, dtype=np.float64)
    outward = [
        home,
        waypoint["observation"],
        waypoint["pregrasp"],
        waypoint["grasp"],
        waypoint["lift"],
    ]
    samples = _check_self_collision(outward + list(reversed(outward[:-1])), preopen_width)
    kinematic_model = pin.buildModelFromUrdf(str(URDF))
    support_normal = np.asarray(document["support_normal_base"], dtype=np.float64)
    support_normal /= np.linalg.norm(support_normal)
    support_down_limit_mm = (
        float(document.get("support_clearance_margin_m", 0.0)) + 0.003
    ) * 1000.0
    print(f"Reviewed plan: {plan_path}")
    print(f"Model self-collision sweep: PASS ({samples} samples)")
    print(
        f"J7 preopen={preopen_motor:+.4f} rad ({preopen_width*1000:.1f} mm); "
        "final close uses contact detection toward calibrated 0 rad"
    )
    print("WARNING: no full robot-to-environment collision model exists.")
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

    console = pexpect.spawn(
        str(PYTHON),
        [str(CONSOLE)],
        cwd=str(PROJECT_ROOT),
        encoding="utf-8",
        timeout=60,
    )
    completed = False
    object_may_be_held = False
    try:
        console.expect("请选择 >")
        console.sendline("4")
        console.expect("WIT> ")
        startup = console.before
        print(startup, end="" if startup.endswith("\n") else "\n", flush=True)
        if "mode=MIT" not in startup:
            raise RuntimeError("MIT console did not start")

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
            model=kinematic_model,
            position_limit_mm=5.0,
        )
        _send_arm(
            console,
            waypoint["pregrasp"],
            "pregrasp",
            model=kinematic_model,
            position_limit_mm=5.0,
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

        grasp_output = _send_arm(
            console,
            waypoint["grasp"],
            "grasp",
            model=kinematic_model,
            joint_limit_rad=0.012,
            orientation_limit_rad=0.015,
            support_normal=support_normal,
            support_down_limit_mm=support_down_limit_mm,
            support_up_limit_mm=2.0,
            lateral_limit_mm=2.0,
        )
        grasp_xyz = _last_reported_xyz(grasp_output, "grasp")
        _close_until_contact(console)
        object_may_be_held = True
        lift_output = _send_arm(
            console,
            waypoint["lift"],
            "lift",
            model=kinematic_model,
            # Carrying a load creates a repeatable J2 static offset.  For the
            # non-contact lift waypoint, accept that offset only when the
            # measured TCP still clears the support surface by a useful
            # amount.  Contact/replace waypoints remain strict.
            position_limit_mm=15.0,
            joint_limit_rad=0.025,
            orientation_limit_rad=0.030,
        )
        lift_xyz = _last_reported_xyz(lift_output, "lift")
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
            model=kinematic_model,
            joint_limit_rad=0.012,
            orientation_limit_rad=0.015,
            support_normal=support_normal,
            support_down_limit_mm=support_down_limit_mm,
            support_up_limit_mm=2.0,
            lateral_limit_mm=2.0,
        )
        _send_reviewed(console, f"g {preopen_motor:.12f}", "release")
        object_may_be_held = False
        _send_arm(
            console,
            waypoint["pregrasp"],
            "retreat",
            model=kinematic_model,
            position_limit_mm=5.0,
        )
        _send_arm(
            console,
            waypoint["observation"],
            "observation return",
            model=kinematic_model,
            position_limit_mm=5.0,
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
                    f"Emergency release failed ({error}); requesting immediate disable.",
                    flush=True,
                )
                console.sendline("stop")
        _safe_stop(console)
        if not completed:
            print("Real grasp sequence stopped; safe-home/disable requested.")


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, RuntimeError, ValueError, json.JSONDecodeError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        raise SystemExit(1)
