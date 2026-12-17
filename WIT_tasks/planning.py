"""RGB-D and grasp planning subprocesses. This module owns no hardware session."""
from __future__ import annotations

from contextlib import contextmanager
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

from WIT_tasks.placement import _append_box_placement

ROOT = Path(__file__).resolve().parents[1]
VISION = ROOT / "WIT_vision"
GRASP = VISION / "graspnet"
# 候选点先扣除同一余量，规划器再加回，指尖最终落在香蕉半高处。
SUPPORT_MARGIN_M = 0.005
# The former 80 mm approach/lift point is outside J4's lower limit for valid
# targets near the front/high edge of the current workspace.  The same saved
# RGB-D frame was verified with 60 mm at all three IK waypoints and through the
# full collision sweep.  Keep enough clearance for an ordinary tabletop pick
# without rejecting an otherwise reachable grasp point.
PREGRASP_DISTANCE_M = 0.060
LIFT_DISTANCE_M = 0.060



def _detection_command(camera_args, output, graspnet):
    # 现场和回放使用同一模型和设备选择规则。
    if graspnet:
        return [
            GRASP / "Wit_Rebot_run.sh",
            GRASP / "tools/Wit_Rebot_infer.py",
            "--target-class", "banana",
            "--output", output,
            *camera_args,
        ]
    return [
        GRASP / "Wit_Rebot_run.sh",
        VISION / "yolo/tools/Wit_Rebot_ordinary_grasp.py",
        "--target-class", "banana", "--simple-dm",
        "--support-clearance-margin", str(SUPPORT_MARGIN_M),
        "--yolo-device", "auto",
        "--output", output,
        *camera_args,
    ]


@contextmanager
def preload_graspnet(frame, output, log, vision_environment, *, extra_args=()):
    """Load once during observation. No camera access, no queued frames."""
    command = _detection_command(["--input", frame, "--wait-for-frame", *extra_args], output, True)
    # Keep stderr off the pipe while the operator is deciding when to capture.
    errors = output.parent / "detection.stderr.log"
    with errors.open("w") as stderr, subprocess.Popen(
        command, cwd=ROOT, env=vision_environment, stdin=subprocess.PIPE,
        stdout=log, stderr=stderr,
    ) as worker:
        def infer():
            if not frame.is_file():
                raise RuntimeError("缺少确认帧，取消 GraspNet 推理")
            worker.communicate(input=b"FRAME\n")
            if worker.returncode:
                _detection_error(errors, worker.returncode, True)
            return _read_detection(output, True)

        try:
            yield infer
        finally:
            if worker.poll() is None:
                worker.terminate()
                try:
                    worker.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    worker.kill()


def detect(camera_args, output, log, *, graspnet, vision_environment, directory):
    command = _detection_command(camera_args, output, graspnet)
    result = subprocess.run(
        command,
        cwd=ROOT, env=vision_environment, stdout=log,
        stderr=subprocess.PIPE, text=True, errors="replace",
    )
    if result.returncode:
        log = directory / "detection.stderr.log"
        log.write_text(result.stderr, encoding="utf-8")
        _detection_error(log, result.returncode, graspnet)
    return _read_detection(output, graspnet)


def _detection_error(log, code, graspnet):
    lines = log.read_text(errors="replace").strip().splitlines()
    reason = next((line for line in reversed(lines) if line.startswith("ERROR:")),
                  lines[-1] if lines else f"识别进程退出码 {code}")
    backend = "GraspNet" if graspnet else "普通几何"
    raise RuntimeError(f"香蕉{backend}识别失败：{reason}\n诊断日志：{log}")


def _read_detection(output, graspnet):
    record = json.loads(output.read_text())
    selected = record["target"]["selected"]
    if selected["class_name"] != "banana":
        raise ValueError("当前帧未选中香蕉")
    candidates = record.get("frames", {}).get("color_optical_frame", [])
    if not candidates:
        backend = "GraspNet" if graspnet else "普通几何"
        scales = record.get("statistics", {}).get("scales", [])
        detail = ""
        if scales:
            radii = "、".join(f"{item['radius_m'] * 1000:g}" for item in scales)
            detail = f"（已尝试半径 {radii} mm，筛选明细见 {output}）"
        raise RuntimeError(f"{backend} 没有生成通过点云安全过滤的抓取候选{detail}")

    return record


def plan_scene(directory: Path, joints, *, hand_eye: Path, payload_path: Path,
               vision_environment: dict, settings: dict, graspnet: bool, place: bool,
               review_candidates=False, status=print, log=None) -> Path:
    """Build a fresh plan from a single scene and the measured capture posture."""
    detection = directory / "banana.json"
    plan = directory / "banana.plan.json"
    box_result = directory / "box.json"
    box_frame = directory / "box_rgbd.npz"
    started = time.perf_counter()
    eye_digest = hashlib.sha256(hand_eye.read_bytes()).hexdigest()
    # Keep the fitted-plane clearance and full robot collision sweep, but
    # use the 60 mm approach/lift distance verified for this workspace.
    plan_command = [sys.executable, GRASP / "tools/Wit_Rebot_grasp_plan_preview.py",
                    "--input", detection, "--output", plan, "--hand-eye", hand_eye,
                    "--payload", payload_path, "--support-clearance-margin", str(SUPPORT_MARGIN_M),
                    "--pregrasp-distance", str(PREGRASP_DISTANCE_M),
                    "--lift-distance", str(LIFT_DISTANCE_M),
                    "--joints-rad=" + ",".join(map(str, joints)), "--no-viewer"]
    if not graspnet:
        plan_command.append("--simple-dm")
    result = subprocess.run(plan_command,
                   cwd=ROOT, env=vision_environment, stdout=log, stderr=log)
    if result.returncode:
        if plan.exists():
            failure = json.loads(plan.read_text())
            if graspnet and review_candidates:
                status(
                    "整机路径未通过；打开橙色诊断候选。"
                    "该窗口不能确认执行，按 Q/Esc 关闭。"
                )
                subprocess.run(
                    [
                        GRASP / "Wit_Rebot_run.sh",
                        GRASP / "tools/Wit_Rebot_review_grasp_plan.py",
                        "--result", detection,
                        "--plan", plan,
                        "--config", GRASP / "config/graspnet.yaml",
                    ],
                    cwd=ROOT,
                    env=vision_environment,
                    stdout=log,
                    stderr=log,
                )
            reason = "路径碰撞检查未通过" if failure.get("collision_rejections") else "当前夹点没有完整可达的抓取路径"
            details = failure.get("details")
            suffix = f"：{details}" if details else ""
            raise RuntimeError(f"{reason}{suffix}，详见 {plan}")
        raise RuntimeError(f"抓取规划进程退出（{result.returncode}），请查看本轮终端或 execution.log")
    planned = json.loads(plan.read_text())
    if hashlib.sha256(hand_eye.read_bytes()).hexdigest() != eye_digest:
        raise RuntimeError("规划期间外参已更改，请重新采集")
    planned["hand_eye_sha256"] = eye_digest
    plan.write_text(json.dumps(planned, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    status(f"抓取规划耗时 {time.perf_counter()-started:.3f} s")
    if graspnet:
        validated = planned.get("validated_candidates") or []
        metrics = planned.get("task_pose_metrics") or {}
        collision = planned.get("collision_sweep") or {}
        status(
            f"完整路径候选 {len(validated) or 1} 个｜"
            f"已选长轴位置 {metrics.get('longitudinal_fraction', 0.5) * 100:.0f}%｜"
            f"接近倾角 {metrics.get('approach_angle_from_support_normal_deg', 0.0):.1f}°｜"
            f"闭合轴误差 {metrics.get('closing_axis_error_from_target_short_axis_deg', 0.0):.1f}°｜"
            f"最小支撑余量 {collision.get('minimum_support_clearance_m', 0.0) * 1000:.1f} mm"
        )
    insertion = planned.get("adaptive_fingertip_insertion")
    if insertion:
        status(
            "夹爪几何修正｜实际内缩 "
            f"{insertion['applied_m'] * 1000:.1f}/"
            f"{insertion['requested_m'] * 1000:.1f} mm｜"
            "斜抓下降 "
            f"{insertion.get('oblique_front_face_lowering_m', 0.0) * 1000:.1f} mm｜"
            "倾角额外下探 "
            f"{insertion.get('oblique_additional_contact_descent_m', 0.0) * 1000:.1f} mm｜"
            "贴近下降 "
            f"{insertion.get('front_mesh_contact_lowering_m', 0.0) * 1000:.1f} mm｜"
            "前端宽度/倾角抬高 "
            f"{insertion.get('front_mesh_normal_lift_m', 0.0) * 1000:.1f} mm"
        )
    if place:
        placement = _append_box_placement(
            plan,
            box_result,
            box_frame,
            hand_eye,
            settings,
        )
        span_note = (
            "小盒模式（尺寸不阻塞）｜"
            if placement.get("box_span_warning")
            else ""
        )
        status(
            "盒子放置路径完成｜盒口短边 "
            f"{placement['estimated_planar_spans_m'][0] * 1000:.0f} mm｜"
            f"{span_note}"
            f"盒沿高度 {placement['estimated_box_height_m'] * 1000:.0f} mm｜"
            "放置倾角 "
            f"{placement['orientation_adjustment']['tilt_magnitude_deg']:.1f}°｜"
            "指爪高于盒沿 "
            f"{placement['minimum_front_finger_height_above_rim_m'] * 1000:.1f} mm"
        )
    if graspnet and review_candidates:
        status(
            "整机路径碰撞检查通过。绿色为最终可执行姿态；"
            "按 Enter 执行，按 Q/Esc 取消。"
        )
        review = subprocess.run(
            [
                GRASP / "Wit_Rebot_run.sh",
                GRASP / "tools/Wit_Rebot_review_grasp_plan.py",
                "--result", detection,
                "--plan", plan,
                "--config", GRASP / "config/graspnet.yaml",
            ],
            cwd=ROOT,
            env=vision_environment,
            stdout=log,
            stderr=log,
        )
        if review.returncode:
            raise RuntimeError("已取消最终 GraspNet 抓取姿态，不会执行机械臂运动")
    return plan
