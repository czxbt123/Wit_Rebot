#!/usr/bin/env python3
"""Move to a reviewed observation pose, then open single-view YOLOE/GraspNet."""

from __future__ import annotations

import argparse
from datetime import datetime
import math
import os
from pathlib import Path
import subprocess
import sys

import pexpect
import yaml


YOLO_ROOT = Path(__file__).resolve().parents[1]
PROJECT_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(PROJECT_ROOT / "WIT_vision"))

from wit_vision.camera.selection import selected_camera_paths  # noqa: E402
from wit_vision.runtime import require_standalone_grasp  # noqa: E402


DEFAULT_POSE = PROJECT_ROOT / "WIT_vision/graspnet/config/graspnet.yaml"
GRASPNET_RECORDS = PROJECT_ROOT / "WIT_vision/graspnet/records"
GRASP_PREVIEW = (
    PROJECT_ROOT / "WIT_vision/graspnet/tools/Wit_Rebot_grasp_plan_preview.py"
)
GRASPNET_RUN = PROJECT_ROOT / "WIT_vision/graspnet/Wit_Rebot_run.sh"
GRASPNET_INFER = PROJECT_ROOT / "WIT_vision/graspnet/tools/Wit_Rebot_infer.py"
ORDINARY_GRASP = PROJECT_ROOT / "WIT_vision/yolo/tools/Wit_Rebot_ordinary_grasp.py"


def grasp_results(ordinary: bool = False) -> set[Path]:
    """Return actual candidate files, excluding generated preview plans."""

    return {
        path.resolve()
        for path in GRASPNET_RECORDS.glob(
            "ordinary_grasp_*.json" if ordinary else "live_grasp_*.json"
        )
        if not path.name.endswith(".plan.json")
    }


def load_joint_command(path: Path) -> tuple[list[float], str]:
    document = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    joints = document.get("ready_joints_rad")
    if joints is None:
        joints = (document.get("banana_demo") or {}).get(
            "observation_joints_rad"
        )
    if not isinstance(joints, list) or len(joints) != 6:
        raise ValueError(
            f"{path}: expected ready_joints_rad or "
            "banana_demo.observation_joints_rad with six values"
        )
    values = [float(value) for value in joints]
    if not all(math.isfinite(value) for value in values):
        raise ValueError(f"{path}: observation pose contains a non-finite value")
    return values, "jr " + " ".join(f"{value:.12f}" for value in values)


def safe_stop_console(console: pexpect.spawn) -> None:
    """Request the console's configured safe-home/disable shutdown."""

    if not console.isalive():
        return
    console.sendline("q")
    try:
        console.expect(pexpect.EOF, timeout=45)
        return
    except (pexpect.EOF, pexpect.TIMEOUT):
        pass
    if console.isalive():
        console.sendcontrol("c")
        try:
            console.expect(pexpect.EOF, timeout=30)
        except (pexpect.EOF, pexpect.TIMEOUT):
            pass


def arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--target-class", required=True)
    parser.add_argument("--pose", type=Path, default=DEFAULT_POSE)
    parser.add_argument("--control-mode", choices=("mit", "posvel"), default="posvel")
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="validate and print the command without enabling or moving the arm",
    )
    parser.add_argument(
        "--skip-plan-preview",
        action="store_true",
        help="close after detection instead of opening the read-only IK/MeshCat preview",
    )
    parser.add_argument(
        "--single-shot",
        action="store_true",
        help="capture one RGB-D frame and run YOLOE/GraspNet without the key-driven window",
    )
    parser.add_argument(
        "--ordinary",
        action="store_true",
        help="use YOLOE + support-plane/OBB geometry without GraspNet",
    )
    parser.add_argument(
        "--auto-confirm",
        action="store_true",
        help="execute the reviewed observation pose without the terminal y/N prompt",
    )
    parser.add_argument(
        "--no-plan-viewer",
        action="store_true",
        help="save the IK plan without opening MeshCat",
    )
    parser.add_argument(
        "--support-clearance-margin",
        type=float,
        default=0.005,
        help="extra support-normal clearance used by the grasp planner [m]",
    )
    return parser.parse_args()


def main() -> int:
    args = arguments()
    require_standalone_grasp()
    pose_path = args.pose.expanduser().resolve()
    joints, command = load_joint_command(pose_path)
    camera_config, _, _ = selected_camera_paths()
    camera_root = camera_config.parent.parent
    vision_env = {**os.environ, "WIT_CAMERA_ROOT": str(camera_root)}
    print(f"Camera: {camera_config}")
    print(f"Observation pose: {pose_path}")
    print("Joints [rad]: [" + ", ".join(f"{value:+.6f}" for value in joints) + "]")
    print(f"Command: {command}")
    print(f"Control mode: {args.control_mode.upper()}")
    if args.dry_run:
        print("Dry run only: no motor was enabled and no camera was opened.")
        return 0

    if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        raise RuntimeError("a desktop DISPLAY or WAYLAND_DISPLAY is required")

    commissioning_python = (
        PROJECT_ROOT / "miniforge3/envs/wit-rebot/bin/python"
    )
    console_script = PROJECT_ROOT / "WIT_commissioning/demos/02_Wit_rebot_kinematics.py"
    viewer = YOLO_ROOT / "tools/Wit_Rebot_live_viewer.py"
    run_script = YOLO_ROOT / "Wit_Rebot_run.sh"
    console = pexpect.spawn(
        str(commissioning_python),
        [str(console_script), "--mode", args.control_mode],
        cwd=str(PROJECT_ROOT),
        encoding="utf-8",
        timeout=45,
    )
    try:
        startup_match = console.expect(
            [r"按回车启动（输入 q 取消）> ", r"WIT> "]
        )
        startup = console.before
        if startup_match == 0:
            console.sendline("")
            console.expect("WIT> ")
            startup += console.before
        print(startup, end="" if startup.endswith("\n") else "\n", flush=True)
        print(f"{args.control_mode.upper()} runtime ready", flush=True)

        confirmation = "y" if args.auto_confirm else input(
            "确认工作区无人、无障碍并执行到观察位？[y/N] "
        ).strip().lower()
        if confirmation not in {"y", "yes"}:
            print("已取消观察位运动。")
            return 2

        console.sendline(command)
        match = console.expect(
            [
                r"Execute this target\? \[y/N\] ",
                r"Target rejected:",
                r"WIT> ",
                pexpect.EOF,
            ]
        )
        preview = console.before
        print(preview, end="" if preview.endswith("\n") else "\n", flush=True)
        if match == 0:
            # Older consoles previewed the target and requested a second
            # confirmation.  The current console executes a validated joint
            # command immediately and returns directly to WIT>.
            console.sendline("y")
            console.expect("WIT> ", timeout=60)
            motion_output = console.before
        elif match == 2:
            motion_output = preview
        else:
            raise RuntimeError("observation target was rejected or the console exited")
        print(
            motion_output,
            end="" if motion_output.endswith("\n") else "\n",
            flush=True,
        )
        lowered = motion_output.lower()
        if "fault:" in lowered or "target rejected:" in lowered:
            raise RuntimeError("motion to observation pose failed")

        results_before = grasp_results(args.ordinary)
        if args.single_shot:
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            prefix = "ordinary_grasp" if args.ordinary else "live_grasp"
            single_output = GRASPNET_RECORDS / f"{prefix}_{stamp}.json"
            print(
                "机械臂已到观察位，正在自动采集单帧并运行 "
                + ("YOLOE 普通几何抓取（不使用 GraspNet）。" if args.ordinary else "YOLOE/GraspNet。"),
                flush=True,
            )
            inference_tool = ORDINARY_GRASP if args.ordinary else GRASPNET_INFER
            inference_args = [
                str(GRASPNET_RUN),
                str(inference_tool),
            ]
            if not args.ordinary:
                inference_args.append("--live")
            else:
                inference_args.extend(
                    [
                        "--simple-dm",
                        "--support-clearance-margin",
                        str(args.support_clearance_margin),
                    ]
                )
            inference_args.extend(
                [
                    "--target-class",
                    args.target_class,
                    "--output",
                    str(single_output),
                ]
            )
            result = subprocess.run(
                inference_args,
                cwd=str(PROJECT_ROOT / "WIT_vision/graspnet"),
                env=vision_env,
                check=False,
            )
        else:
            print(
                "机械臂已到观察位，正在打开单视角识别。按 G 运行 GraspNet，"
                "按 Q/Esc 关闭窗口。",
                flush=True,
            )
            result = subprocess.run(
                [
                    str(run_script),
                    str(viewer),
                    "--target-class",
                    args.target_class,
                ],
                cwd=str(YOLO_ROOT),
                env=vision_env,
                check=False,
            )
        if result.returncode != 0:
            raise RuntimeError(f"vision viewer exited with code {result.returncode}")
        new_results = grasp_results(args.ordinary) - results_before
        if args.skip_plan_preview:
            print("已按参数跳过抓取轨迹预演。", flush=True)
        elif not new_results:
            print(
                "本次没有生成新的安全抓取结果，跳过 IK/MeshCat 预演。"
                "请在识别窗口中按 G 后再关闭窗口。",
                flush=True,
            )
        else:
            newest = max(new_results, key=lambda path: path.stat().st_mtime)
            print(
                f"正在将安全候选转换为预抓取/抓取/抬升轨迹：{newest.name}",
                flush=True,
            )
            preview_command = [
                str(commissioning_python),
                str(GRASP_PREVIEW),
                "--input",
                str(newest),
                "--hand-eye",
                str(camera_root / "calibration/hand_eye.yaml"),
                "--support-clearance-margin",
                str(args.support_clearance_margin),
            ]
            if args.ordinary:
                preview_command.append("--simple-dm")
            if args.no_plan_viewer:
                preview_command.append("--no-viewer")
            preview = subprocess.run(
                preview_command,
                cwd=str(PROJECT_ROOT),
                env=vision_env,
                check=False,
            )
            if preview.returncode == 2:
                print(
                    "已遍历全部安全候选和允许的局部姿态调整，但预抓取/抓取/抬升"
                    "仍没有完整可达 IK。"
                    "已生成不可达 MeshCat 诊断，接下来执行安全回零。",
                    flush=True,
                )
                return 3
            if preview.returncode != 0:
                raise RuntimeError(
                    f"read-only grasp plan preview exited with code {preview.returncode}"
                )
        return 0
    finally:
        print("正在请求安全回零并失能机械臂……", flush=True)
        safe_stop_console(console)


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, RuntimeError, ValueError, yaml.YAMLError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        raise SystemExit(1)
