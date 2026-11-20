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


def _wait_for_sample(dataset: Path, expected: int, timeout_s: float) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        count = _sample_count(dataset)
        if count >= expected:
            return
        time.sleep(0.2)
    raise RuntimeError(
        f"capture timeout: expected sample {expected}, found {_sample_count(dataset)}"
    )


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
        "--control-mode", choices=("mit", "posvel"), default="mit"
    )
    parser.add_argument("--capture-timeout", type=float, default=20.0)
    parser.add_argument("--plan", type=Path, default=PLAN)
    parser.add_argument("--dataset", type=Path, default=DATASET)
    parser.add_argument("--capture-log", type=Path, default=CAPTURE_LOG)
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
    args = parser.parse_args()

    command_offsets = _six_values(
        args.joint_command_offsets, "--joint-command-offsets"
    )

    plan_path = args.plan.expanduser().resolve()
    dataset = args.dataset.expanduser().resolve()
    capture_log_path = args.capture_log.expanduser().resolve()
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
    existing_samples = _sample_count(dataset)
    if existing_samples and not args.resume:
        raise RuntimeError(
            "hand_eye dataset already exists; use --resume or archive it"
        )
    if existing_samples >= capture_count:
        raise RuntimeError("hand_eye dataset already satisfies this plan")

    start_index = 0
    replay_capture_index = None
    if args.resume and existing_samples:
        seen = 0
        for index, pose in enumerate(poses):
            if bool(pose.get("capture", False)):
                seen += 1
                if seen == existing_samples:
                    start_index = index
                    replay_capture_index = index
                    break
        else:
            raise RuntimeError(
                "existing sample count does not match a capture in this plan"
            )
        print(
            f"Resume: replay pose {poses[start_index]['name']} and continue "
            f"from {existing_samples}/{capture_count}",
            flush=True,
        )

    commissioning_python = (
        PROJECT_ROOT / "miniforge3" / "envs" / "wit-pinocchio" / "bin" / "python"
    )
    console_script = PROJECT_ROOT / "WIT_commissioning" / "tools" / "kinematics_console.py"
    camera_run = CAMERA_ROOT / "run.sh"

    console = pexpect.spawn(
        str(commissioning_python),
        [str(console_script)],
        cwd=str(PROJECT_ROOT),
        encoding="utf-8",
        timeout=45,
    )
    capture = None
    capture_log = None
    completed = False
    try:
        console.expect("请选择 >")
        console.sendline("4" if args.control_mode == "mit" else "3")
        console.expect("WIT> ")
        startup = console.before
        if "Kinematics read-only RPC listening" not in startup:
            raise RuntimeError(
                f"{args.control_mode.upper()} read-only RPC did not start"
            )
        runtime_mode_name = (
            "MIT" if args.control_mode == "mit" else "POS_VEL"
        )
        if f"mode={runtime_mode_name}" not in startup:
            raise RuntimeError(
                f"requested {runtime_mode_name} but runtime mode differs"
            )
        print(
            f"{runtime_mode_name} active; read-only feedback RPC verified",
            flush=True,
        )

        capture_log_path.parent.mkdir(parents=True, exist_ok=True)
        capture_log = capture_log_path.open("w", encoding="utf-8")
        capture = subprocess.Popen(
            [
                str(camera_run),
                "tools/hand_eye_capture.py",
                "--output",
                str(dataset.parent),
                "--auto",
                "--target-count",
                str(capture_count),
                "--settle-seconds",
                "1.5",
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

        expected_samples = existing_samples
        for zero_index in range(start_index, len(poses)):
            pose = poses[zero_index]
            index = zero_index + 1
            name = str(pose.get("name", f"pose_{index}"))
            console.sendline(_joint_command(pose, command_offsets))
            match = console.expect(
                [r"Execute this target\? \[y/N\] ", r"Target rejected:", pexpect.EOF]
            )
            if match != 0:
                raise RuntimeError(
                    f"{name}: target preview rejected or console exited: "
                    + console.before[-1200:]
                )
            console.sendline("y")
            console.expect("WIT> ", timeout=45)
            motion_output = console.before
            if "fault:" in motion_output.lower() or "Target rejected:" in motion_output:
                raise RuntimeError(f"{name}: motion failed: {motion_output[-1200:]}")
            if capture is not None and capture.poll() not in (None, 0):
                raise RuntimeError(
                    f"camera collector exited with code {capture.returncode}; "
                    f"see {capture_log_path}"
                )
            should_capture = bool(pose.get("capture", False)) and (
                zero_index != replay_capture_index
            )
            if should_capture:
                expected_samples += 1
                _wait_for_sample(dataset, expected_samples, args.capture_timeout)
                print(
                    f"[{index:02d}/{len(poses):02d}] {name}: "
                    f"captured {expected_samples}/{capture_count}",
                    flush=True,
                )
            else:
                print(
                    f"[{index:02d}/{len(poses):02d}] {name}: transit complete",
                    flush=True,
                )

        if capture is None:
            raise RuntimeError("camera collector did not start")
        capture.wait(timeout=15)
        if capture.returncode != 0 or _sample_count(dataset) != capture_count:
            raise RuntimeError(
                "collector result "
                f"code={capture.returncode}, samples={_sample_count(dataset)}"
            )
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


if __name__ == "__main__":
    raise SystemExit(main())
