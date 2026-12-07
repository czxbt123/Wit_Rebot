#!/usr/bin/env python3
"""Execute a reviewed hand-eye joint plan and coordinate automatic capture."""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time

import pexpect
import yaml

from wit_vision.calibration.robot_pose import WitdSnapshotClient


CAMERA_ROOT = Path(__file__).resolve().parents[1]
PROJECT_ROOT = Path(__file__).resolve().parents[4]
PLAN = CAMERA_ROOT / "records" / "calibration" / "hand_eye_auto" / "plan.yaml"
DATASET = CAMERA_ROOT / "records" / "calibration" / "hand_eye" / "dataset.json"
CAPTURE_LOG = (
    CAMERA_ROOT / "records" / "calibration" / "hand_eye_auto" / "capture.log"
)


def _sample_count(dataset: Path) -> int:
    if not dataset.exists():
        return 0
    try:
        data = json.loads(dataset.read_text(encoding="utf-8"))
        return len(data.get("samples", []))
    except (OSError, ValueError, TypeError):
        return 0


def _wait_for_sample(
    dataset: Path,
    expected: int,
    timeout_s: float,
    collector: subprocess.Popen | None = None,
) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        count = _sample_count(dataset)
        if count >= expected:
            return
        if collector is not None and collector.poll() is not None:
            raise RuntimeError(
                f"camera collector exited with code {collector.returncode} "
                f"before sample {expected}"
            )
        time.sleep(0.2)
    raise RuntimeError(
        f"capture timeout: expected sample {expected}, found {_sample_count(dataset)}"
    )


def _wait_for_read_only_rpc(
    endpoint: str = "127.0.0.1:8765", timeout_s: float = 8.0
) -> dict:
    """Verify the live RPC instead of depending on buffered console text."""
    client = WitdSnapshotClient(endpoint, timeout_s=1.0)
    deadline = time.monotonic() + timeout_s
    last_error: Exception | None = None
    while time.monotonic() < deadline:
        try:
            hello = client.request("HELLO")
            if hello.get("protocol") != "WIT_RPC/1":
                raise RuntimeError("unexpected witd RPC protocol")
            snapshot = client.request("SNAPSHOT")
            if snapshot.get("state") != "active":
                raise RuntimeError(
                    f"runtime is {snapshot.get('state', 'unknown')}, not active"
                )
            motors = {
                item.get("joint_name"): item
                for item in snapshot.get("motors", [])
                if isinstance(item, dict)
            }
            offline = [
                f"joint{index}"
                for index in range(1, 7)
                if not motors.get(f"joint{index}", {}).get("online", False)
            ]
            if offline:
                raise RuntimeError("offline joints: " + ", ".join(offline))
            return snapshot
        except (ConnectionError, OSError, RuntimeError, ValueError) as error:
            last_error = error
            time.sleep(0.2)
    raise RuntimeError(f"read-only RPC verification failed: {last_error}")


def _six_values(text: str, label: str) -> list[float]:
    values = [float(value.strip()) for value in text.split(",")]
    if len(values) != 6:
        raise ValueError(f"{label} requires six comma-separated values")
    return values


def _joint_command(pose: dict, command_offsets: list[float]) -> str:
    joints = pose.get("joints_rad")
    if not isinstance(joints, list) or len(joints) != 6:
        raise ValueError(f"{pose.get('name', '<unnamed>')}: invalid joints_rad")
    commands = [
        float(value) + offset
        for value, offset in zip(joints, command_offsets)
    ]
    return "jr " + " ".join(f"{value:.12f}" for value in commands)


def _execute_joint_pose(
    console: pexpect.spawn,
    pose: dict,
    command_offsets: list[float],
) -> str:
    """Run one reviewed target through either supported console protocol."""
    name = str(pose.get("name", "<unnamed>"))
    console.sendline(_joint_command(pose, command_offsets))
    match = console.expect(
        [
            r"Execute this target\? \[y/N\] ",
            r"Target rejected:",
            r"WIT> ",
            pexpect.EOF,
        ]
    )
    if match == 0:
        console.sendline("y")
        console.expect("WIT> ", timeout=60)
        output = console.before
    elif match == 2:
        output = console.before
    else:
        raise RuntimeError(
            f"{name}: target preview rejected or console exited: "
            + console.before[-1200:]
        )
    if "fault:" in output.lower() or "Target rejected:" in output:
        raise RuntimeError(f"{name}: motion failed: {output[-1200:]}")
    return output


def _safe_stop_console(child: pexpect.spawn) -> None:
    if not child.isalive():
        return
    child.sendline("q")
    try:
        child.expect(pexpect.EOF, timeout=30)
        return
    except (pexpect.TIMEOUT, pexpect.EOF):
        pass
    if child.isalive():
        child.sendcontrol("c")
        try:
            child.expect(pexpect.EOF, timeout=30)
        except (pexpect.TIMEOUT, pexpect.EOF):
            pass


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--resume", action="store_true")
    parser.add_argument(
        "--motion-only",
        action="store_true",
        help=(
            "replay the reviewed path without using the camera; save live "
            "joint feedback at every capture pose for controller comparison"
        ),
    )
    parser.add_argument(
        "--motion-report",
        type=Path,
        help="JSON output used with --motion-only",
    )
    parser.add_argument(
        "--control-mode", choices=("mit", "posvel"), default="mit"
    )
    parser.add_argument("--capture-timeout", type=float, default=45.0)
    parser.add_argument(
        "--capture-minimum-corners",
        type=int,
        default=30,
        help="minimum detected ChArUco corners accepted for each sample",
    )
    # Panthera velocity feedback is a 200 Hz derivative of quantized encoder
    # positions and can spike near 0.23 rad/s while the joint moves only one
    # encoder count. Per-pose capture starts after the controller settle phase,
    # so actual stationarity is guarded by joint delta and accumulated drift.
    parser.add_argument("--capture-maximum-speed", type=float, default=0.25)
    parser.add_argument(
        "--capture-maximum-joint-delta", type=float, default=0.004
    )
    parser.add_argument(
        "--capture-maximum-settle-drift", type=float, default=0.0065
    )
    parser.add_argument("--plan", type=Path, default=PLAN)
    parser.add_argument("--dataset", type=Path, default=DATASET)
    parser.add_argument("--capture-log", type=Path, default=CAPTURE_LOG)
    parser.add_argument(
        "--continuous-capture",
        action="store_true",
        help=(
            "keep one live ChArUco camera window open for the complete path; "
            "each reviewed capture pose explicitly triggers exactly one sample"
        ),
    )
    parser.add_argument(
        "--maximum-adjacent-step",
        type=float,
        default=0.25,
        help="largest reviewed per-joint step allowed between plan entries",
    )
    parser.add_argument(
        "--joint-command-offsets",
        default="0,0,0,0,0,0",
        help=(
            "six model-radian offsets added to every stored plan pose; use "
            "the negative active zero offsets to replay legacy raw positions"
        ),
    )
    parser.add_argument(
        "--motion-velocity-limit",
        type=float,
        help="temporary six-axis velocity limit for this acquisition run",
    )
    parser.add_argument(
        "--move-duration-s",
        type=float,
        help="temporary minimum trajectory duration for this acquisition run",
    )
    args = parser.parse_args()

    if args.capture_minimum_corners < 4:
        raise ValueError("--capture-minimum-corners must be at least 4")
    if args.motion_report is not None and not args.motion_only:
        raise ValueError("--motion-report requires --motion-only")

    command_offsets = _six_values(
        args.joint_command_offsets, "--joint-command-offsets"
    )

    plan_path = args.plan.expanduser().resolve()
    dataset = args.dataset.expanduser().resolve()
    capture_log_path = args.capture_log.expanduser().resolve()
    capture_trigger_path = dataset.parent / "capture.trigger"
    plan = yaml.safe_load(plan_path.read_text(encoding="utf-8")) or {}
    poses = plan.get("poses")
    if plan.get("mode") != "full" or not isinstance(poses, list):
        raise ValueError("plan.yaml must contain a full reviewed pose plan")
    capture_count = sum(bool(pose.get("capture", False)) for pose in poses)
    if capture_count < 8:
        raise ValueError("automatic hand-eye plan requires at least 8 captures")
    for pose in poses:
        _joint_command(pose, command_offsets)
        if (
            float(pose.get("maximum_step_from_previous_rad", 99.0))
            > args.maximum_adjacent_step
        ):
            raise ValueError(f"{pose.get('name')}: unsafe adjacent joint step")
    ready_pose = plan.get("ready_pose")
    if ready_pose is not None:
        if not isinstance(ready_pose, dict):
            raise ValueError("ready_pose must be a mapping")
        _joint_command(ready_pose, command_offsets)

    print(
        f"Validated plan: {len(poses)} motion poses, {capture_count} captures",
        flush=True,
    )
    print(
        "Joint command offsets [rad]: ["
        + ", ".join(f"{value:+.6f}" for value in command_offsets)
        + "]",
        flush=True,
    )
    if args.dry_run:
        return 0
    existing_samples = 0 if args.motion_only else _sample_count(dataset)
    if existing_samples and not args.resume:
        raise RuntimeError(
            "hand_eye dataset already exists; use --resume or archive it"
        )
    if existing_samples >= capture_count:
        raise RuntimeError("hand_eye dataset already satisfies this plan")

    if args.resume and existing_samples:
        if existing_samples > capture_count:
            raise RuntimeError(
                "existing sample count exceeds captures in this plan"
            )
        print(
            "Resume: replay the complete safety path, skip the first "
            f"{existing_samples} completed captures, then continue to "
            f"{capture_count}",
            flush=True,
        )

    commissioning_python = (
        PROJECT_ROOT / "miniforge3" / "envs" / "wit-pinocchio" / "bin" / "python"
    )
    console_script = (
        PROJECT_ROOT / "WIT_commissioning" / "demos" / "02_Wit_rebot_kinematics.py"
    )
    camera_run = CAMERA_ROOT / "Wit_Rebot_run.sh"

    console_environment = dict(os.environ)
    if args.motion_velocity_limit is not None:
        if args.motion_velocity_limit <= 0.0:
            raise ValueError("--motion-velocity-limit must be positive")
        six_velocity = ",".join([f"{args.motion_velocity_limit:g}"] * 6)
        console_environment["WIT_KINEMATICS_JOINT_VELOCITY_LIMITS"] = six_velocity
        console_environment["WIT_KINEMATICS_POSVEL_MAX_VELOCITIES"] = six_velocity
    if args.move_duration_s is not None:
        if args.move_duration_s <= 0.0:
            raise ValueError("--move-duration-s must be positive")
        console_environment["WIT_KINEMATICS_MOVE_DURATION_S"] = (
            f"{args.move_duration_s:g}"
        )

    console = pexpect.spawn(
        str(commissioning_python),
        [str(console_script), "--mode", args.control_mode],
        cwd=str(PROJECT_ROOT),
        env=console_environment,
        encoding="utf-8",
        timeout=45,
    )
    capture = None
    capture_log = None
    motion_samples: list[dict] = []
    completed = False
    try:
        console.expect("按回车启动（输入 q 取消）> ")
        console.sendline("")
        console.expect("WIT> ")
        runtime_mode_name = (
            "MIT" if args.control_mode == "mit" else "POS_VEL"
        )
        _wait_for_read_only_rpc()
        print(
            f"{runtime_mode_name} active; read-only feedback RPC verified",
            flush=True,
        )

        capture_log_path.parent.mkdir(parents=True, exist_ok=True)
        capture_log = capture_log_path.open(
            "a" if args.resume else "w", encoding="utf-8"
        )

        if args.continuous_capture and not args.motion_only:
            capture_trigger_path.unlink(missing_ok=True)
            capture = subprocess.Popen(
                [
                    str(camera_run),
                    "tools/Wit_Rebot_hand_eye_capture.py",
                    "--output",
                    str(dataset.parent),
                    "--auto",
                    "--target-count",
                    str(capture_count),
                    "--external-trigger-file",
                    str(capture_trigger_path),
                    "--settle-seconds",
                    "1.5",
                    "--minimum-corners",
                    str(args.capture_minimum_corners),
                    "--maximum-speed",
                    f"{args.capture_maximum_speed:g}",
                    "--maximum-joint-delta",
                    f"{args.capture_maximum_joint_delta:g}",
                    "--maximum-settle-drift",
                    f"{args.capture_maximum_settle_drift:g}",
                    "--minimum-translation-change",
                    "0.03",
                    "--minimum-rotation-change-deg",
                    "10.0",
                ],
                cwd=CAMERA_ROOT,
                stdout=capture_log,
                stderr=subprocess.STDOUT,
                env={**os.environ, "PYTHONUNBUFFERED": "1"},
            )
            time.sleep(1.0)
            if capture.poll() is not None:
                raise RuntimeError(
                    f"camera collector exited with code {capture.returncode}; "
                    f"see {capture_log_path}"
                )
            print(
                "Continuous ChArUco camera window active; "
                "capture is armed only at reviewed poses",
                flush=True,
            )

        expected_samples = existing_samples
        capture_pose_index = 0
        if ready_pose is not None:
            _execute_joint_pose(console, ready_pose, command_offsets)
            if not args.motion_only:
                print(
                    "已到与抓取 Demo 相同的观察位。确认标定板完整清晰且固定不动，"
                    "按 Enter 继续（输入 q 退出）。",
                    flush=True,
                )
                response = input().strip().lower()
                if response == "q":
                    raise RuntimeError(
                        "operator cancelled at calibration ready pose"
                    )
        for zero_index in range(len(poses)):
            if (
                args.continuous_capture
                and capture is not None
                and capture.poll() is not None
            ):
                raise RuntimeError(
                    f"camera collector exited with code {capture.returncode}; "
                    f"see {capture_log_path}"
                )
            pose = poses[zero_index]
            index = zero_index + 1
            name = str(pose.get("name", f"pose_{index}"))
            _execute_joint_pose(console, pose, command_offsets)
            is_capture_pose = bool(pose.get("capture", False))
            if is_capture_pose:
                capture_pose_index += 1
            if args.motion_only and is_capture_pose:
                snapshot = _wait_for_read_only_rpc()
                motors = {
                    item.get("joint_name"): item
                    for item in snapshot.get("motors", [])
                    if isinstance(item, dict)
                }
                actual = [
                    float(motors[f"joint{axis}"]["position"])
                    for axis in range(1, 7)
                ]
                target = [
                    float(value) + offset
                    for value, offset in zip(
                        pose["joints_rad"], command_offsets
                    )
                ]
                motion_samples.append(
                    {
                        "index": capture_pose_index,
                        "name": name,
                        "target_joints_rad": target,
                        "actual_joints_rad": actual,
                        "error_joints_rad": [
                            measured - commanded
                            for measured, commanded in zip(actual, target)
                        ],
                        "velocity_joints_rad_s": [
                            float(motors[f"joint{axis}"]["velocity"])
                            for axis in range(1, 7)
                        ],
                    }
                )
                print(
                    f"[{index:02d}/{len(poses):02d}] {name}: "
                    f"feedback {capture_pose_index}/{capture_count}",
                    flush=True,
                )
            should_capture = (
                not args.motion_only
                and is_capture_pose
                and capture_pose_index > existing_samples
            )
            if should_capture:
                expected_samples += 1
                if args.continuous_capture:
                    capture_trigger_path.write_text(
                        f"{expected_samples}\n", encoding="utf-8"
                    )
                else:
                    capture = subprocess.Popen(
                        [
                            str(camera_run),
                            "tools/Wit_Rebot_hand_eye_capture.py",
                            "--output",
                            str(dataset.parent),
                            "--auto",
                            "--single-shot",
                            "--settle-seconds",
                            "1.5",
                            "--minimum-corners",
                            str(args.capture_minimum_corners),
                            "--maximum-speed",
                            f"{args.capture_maximum_speed:g}",
                            "--maximum-joint-delta",
                            f"{args.capture_maximum_joint_delta:g}",
                            "--maximum-settle-drift",
                            f"{args.capture_maximum_settle_drift:g}",
                            "--minimum-translation-change",
                            "0.03",
                            "--minimum-rotation-change-deg",
                            "10.0",
                        ],
                        cwd=CAMERA_ROOT,
                        stdout=capture_log,
                        stderr=subprocess.STDOUT,
                        env={**os.environ, "PYTHONUNBUFFERED": "1"},
                    )
                _wait_for_sample(
                    dataset,
                    expected_samples,
                    args.capture_timeout,
                    capture,
                )
                if not args.continuous_capture:
                    capture.wait(timeout=10)
                    if capture.returncode != 0:
                        raise RuntimeError(
                            f"camera collector exited with code {capture.returncode}; "
                            f"see {capture_log_path}"
                        )
                    capture = None
                print(
                    f"[{index:02d}/{len(poses):02d}] {name}: "
                    f"captured {expected_samples}/{capture_count}",
                    flush=True,
                )
            elif not (args.motion_only and is_capture_pose):
                print(
                    f"[{index:02d}/{len(poses):02d}] {name}: transit complete",
                    flush=True,
                )

        if args.motion_only:
            if len(motion_samples) != capture_count:
                raise RuntimeError(
                    f"motion feedback samples={len(motion_samples)}"
                )
            report_path = (
                args.motion_report.expanduser().resolve()
                if args.motion_report is not None
                else plan_path.with_name(
                    f"motion_{args.control_mode}_{int(time.time())}.json"
                )
            )
            report_path.parent.mkdir(parents=True, exist_ok=True)
            report_path.write_text(
                json.dumps(
                    {
                        "schema_version": 1,
                        "control_mode": args.control_mode,
                        "plan": str(plan_path),
                        "samples": motion_samples,
                    },
                    indent=2,
                )
                + "\n",
                encoding="utf-8",
            )
            print(f"Motion report: {report_path}", flush=True)
        elif _sample_count(dataset) != capture_count:
            raise RuntimeError(
                f"collector result samples={_sample_count(dataset)}"
            )
        if args.continuous_capture and capture is not None:
            capture.wait(timeout=10)
            if capture.returncode != 0:
                raise RuntimeError(
                    f"camera collector exited with code {capture.returncode}; "
                    f"see {capture_log_path}"
                )
            capture = None
        console.sendline("q")
        console.expect(pexpect.EOF, timeout=30)
        completed = True
        print("Automatic trajectory complete; safe-home finished", flush=True)
        return 0
    finally:
        if not completed:
            _safe_stop_console(console)
        if capture is not None and capture.poll() is None:
            capture.terminate()
            try:
                capture.wait(timeout=5)
            except subprocess.TimeoutExpired:
                capture.kill()
                capture.wait(timeout=5)
        if capture_log is not None:
            capture_log.close()
        if args.continuous_capture:
            capture_trigger_path.unlink(missing_ok=True)


if __name__ == "__main__":
    raise SystemExit(main())
