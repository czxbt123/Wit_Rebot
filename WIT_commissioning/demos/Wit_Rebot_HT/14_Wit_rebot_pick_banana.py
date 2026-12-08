#!/usr/bin/env python3
"""用 Gemini Pro Plus 在观察位识别香蕉，以指尖 TCP 软夹取。"""

import argparse
from contextlib import nullcontext, redirect_stdout
from importlib.util import find_spec
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
VISION = ROOT / "WIT_vision"
CAMERA = VISION / "camera/geminiproplus"
GRASP = VISION / "graspnet"
RECORDS = GRASP / "records"
REFERENCE = RECORDS / "ordinary_grasp_20261201_134049"
# 候选点先扣除同一余量，规划器再加回，指尖最终落在香蕉半高处。
SUPPORT_MARGIN_M = 0.005
# The former 80 mm approach/lift point is outside J4's lower limit for valid
# targets near the front/high edge of the current workspace.  The same saved
# RGB-D frame was verified with 60 mm at all three IK waypoints and through the
# full collision sweep.  Keep enough clearance for an ordinary tabletop pick
# without rejecting an otherwise reachable grasp point.
PREGRASP_DISTANCE_M = 0.060
LIFT_DISTANCE_M = 0.060


def _ensure_runtime_python():
    """Keep the documented ``python 14_*.py`` command environment-neutral."""
    if find_spec("pinocchio") is not None and find_spec("numpy") is not None:
        return
    python = Path("/home/lyl/miniforge3/envs/wit-pinocchio/bin/python")
    if not python.is_file() or not os.access(python, os.X_OK):
        raise RuntimeError(
            "缺少 Pinocchio/Numpy，且未找到 "
            "/home/lyl/miniforge3/envs/wit-pinocchio/bin/python"
        )
    marker = "WIT_BANANA_DEMO_BOOTSTRAPPED"
    if os.environ.get(marker) == "1":
        raise RuntimeError("wit-pinocchio 环境仍缺少 14 号 Demo 依赖")
    environment = dict(os.environ)
    environment[marker] = "1"
    os.execve(
        str(python),
        [str(python), str(Path(__file__).resolve()), *sys.argv[1:]],
        environment,
    )


def _destination_frame(source, output):
    """Publish the destination mask as an ordinary cached YOLO target."""

    import numpy as np

    with np.load(source) as saved:
        required = {
            "destination_mask",
            "destination_class",
            "destination_score",
            "destination_bbox_xyxy",
        }
        missing = sorted(required - set(saved.files))
        if missing:
            raise RuntimeError(
                "确认帧没有有效盒子检测：" + ", ".join(missing)
            )
        values = {name: saved[name] for name in saved.files}
    for suffix in ("mask", "class", "score", "bbox_xyxy"):
        values[f"selected_target_{suffix}"] = values[f"destination_{suffix}"]
    np.savez_compressed(output, **values)


def _matrix(value, label):
    import numpy as np

    result = np.asarray(value, dtype=np.float64)
    if result.shape != (4, 4) or not np.all(np.isfinite(result)):
        raise ValueError(f"{label} 必须是有限的 4x4 变换矩阵")
    return result


def _box_release_rotation(lift_rotation, box_normal):
    """Point the TCP approach axis into the box while preserving planar yaw.

    ``tcp_link`` uses local +X as the gripper approach direction.  A banana
    grasp can legitimately inherit a tilted local support normal, but carrying
    that tilt to a distant box unnecessarily consumes J3/J4 travel and can
    make an otherwise reachable box centre fail IK.  At placement, align +X
    with the inward box normal and retain the projection of the held object's
    local +Z axis, so the banana keeps its reviewed in-plane orientation.
    """

    import numpy as np

    rotation = np.asarray(lift_rotation, dtype=np.float64)
    normal = np.asarray(box_normal, dtype=np.float64)
    if rotation.shape != (3, 3) or normal.shape != (3,):
        raise ValueError("放置姿态或盒口法向维度不正确")
    norm = float(np.linalg.norm(normal))
    if not np.isfinite(norm) or norm < 1e-9:
        raise ValueError("盒口法向无效")
    normal /= norm
    approach = -normal
    planar_long = rotation[:, 2] - approach * float(rotation[:, 2] @ approach)
    planar_norm = float(np.linalg.norm(planar_long))
    if planar_norm < 1e-6:
        # Degenerate only when the saved long axis is parallel to approach;
        # select the least-parallel base axis deterministically.
        candidates = np.eye(3)
        reference = min(candidates, key=lambda axis: abs(float(axis @ approach)))
        planar_long = reference - approach * float(reference @ approach)
        planar_norm = float(np.linalg.norm(planar_long))
    planar_long /= planar_norm
    closing = np.cross(planar_long, approach)
    closing /= np.linalg.norm(closing)
    planar_long = np.cross(approach, closing)
    result = np.column_stack((approach, closing, planar_long))
    if np.linalg.det(result) < 0.999:
        raise RuntimeError("盒口释放姿态不是有效的右手坐标系")
    return result


def _append_box_placement(plan_path, box_result_path, box_frame_path, hand_eye, settings):
    """Add reviewed carry/place/retreat IK waypoints to a banana plan."""

    import numpy as np
    from wit_pinocchio.kinematics import (
        compute_fk,
        get_end_effector_frame_id,
        load_robot_model,
        pad_q_for_model,
        pos_rot_to_se3,
        solve_ik,
    )

    plan = json.loads(plan_path.read_text(encoding="utf-8"))
    box = json.loads(box_result_path.read_text(encoding="utf-8"))
    selected = box["target"]["selected"]
    placement_cfg = settings["banana_to_box_demo"]
    score = float(selected["score"])
    minimum_score = float(placement_cfg["minimum_destination_score"])
    if selected["class_name"].strip().lower() != str(
        placement_cfg["destination_class"]
    ).strip().lower():
        raise RuntimeError("放置目标不是配置要求的盒子")
    if score < minimum_score:
        raise RuntimeError(
            f"盒子置信度 {score:.3f} 低于门限 {minimum_score:.3f}"
        )

    current = np.asarray(plan["current_arm_joints_rad"], dtype=np.float64)
    model = load_robot_model()
    _, _, base_from_gripper = compute_fk(
        model,
        pad_q_for_model(model, current, controlled_joints=6),
    )
    import yaml

    hand_eye_document = yaml.safe_load(hand_eye.read_text(encoding="utf-8"))
    gripper_from_color = _matrix(
        hand_eye_document["selected"]["gripper_from_camera"],
        "手眼外参 selected.gripper_from_camera",
    )
    base_from_color = base_from_gripper @ gripper_from_color
    with np.load(box_frame_path) as saved:
        color_from_depth = _matrix(saved["color_from_depth"], "color_from_depth")
    base_from_depth = base_from_color @ color_from_depth

    support = box["target"]["support_surface"]
    normal_depth = np.asarray(support["normal_depth_frame"], dtype=np.float64)
    normal_base = base_from_depth[:3, :3] @ normal_depth
    normal_base /= np.linalg.norm(normal_base)
    reviewed_normal = np.asarray(plan["support_normal_base"], dtype=np.float64)
    reviewed_normal /= np.linalg.norm(reviewed_normal)
    normal_sign = 1.0
    if float(normal_base @ reviewed_normal) < 0.0:
        normal_base = -normal_base
        normal_sign = -1.0
    if float(normal_base @ reviewed_normal) < 0.95:
        raise RuntimeError("香蕉与盒子拟合出的支撑面方向不一致")

    with np.load(box_result_path.with_suffix(".npz")) as saved:
        target_cloud_depth = np.asarray(saved["target_cloud"], dtype=np.float64)
    support_offset = float(support["offset"])
    heights = normal_sign * (
        target_cloud_depth @ normal_depth + support_offset
    )
    # An open box mask is dominated by its bottom, so the generic object's
    # median height is only a few millimetres.  The upper wall population is
    # the rim: use a robust high percentile instead of the median or maximum.
    box_height = float(np.quantile(heights, 0.95))
    if not 0.015 <= box_height <= 0.30:
        raise RuntimeError(f"盒沿高度 {box_height:.3f} m 不可信")
    target_cloud_base = (
        target_cloud_depth @ base_from_depth[:3, :3].T
        + base_from_depth[:3, 3]
    )
    bottom_limit = float(np.quantile(heights, 0.50))
    bottom_points = target_cloud_base[heights <= bottom_limit]
    if len(bottom_points) < 512:
        raise RuntimeError("盒底有效深度点不足，无法确定投放中心")
    bottom_center = np.median(bottom_points, axis=0)
    bottom_height = float(np.median(heights[heights <= bottom_limit]))
    rim_center = bottom_center + normal_base * (box_height - bottom_height)
    centered = target_cloud_base - np.median(target_cloud_base, axis=0)
    planar = centered - np.outer(centered @ normal_base, normal_base)
    covariance = planar.T @ planar / max(len(planar), 1)
    eigenvalues, eigenvectors = np.linalg.eigh(covariance)
    axes = eigenvectors[:, np.argsort(eigenvalues)[::-1]].T
    spans = []
    for axis in axes[:2]:
        coordinates = planar @ axis
        spans.append(float(np.quantile(coordinates, 0.95) - np.quantile(coordinates, 0.05)))
    spans.sort()
    minimum_span = float(placement_cfg["minimum_box_span_m"])
    if spans[0] < minimum_span:
        raise RuntimeError(
            f"盒子短边仅 {spans[0]*1000:.1f} mm，低于安全门限 "
            f"{minimum_span*1000:.1f} mm"
        )

    by_name = {item["name"]: item for item in plan["waypoints"]}
    lift = _matrix(by_name["lift"]["base_from_tcp"], "lift.base_from_tcp")
    lift_joints = np.asarray(by_name["lift"]["arm_joints_rad"], dtype=np.float64)
    approach_clearance = float(placement_cfg["approach_above_rim_m"])
    release_clearance = float(placement_cfg["release_above_rim_m"])
    if not 0.01 <= release_clearance < approach_clearance <= 0.25:
        raise ValueError("盒子放置高度参数不合法")

    approach = lift.copy()
    approach[:3, :3] = _box_release_rotation(lift[:3, :3], normal_base)
    approach[:3, 3] = rim_center + normal_base * approach_clearance
    release = approach.copy()
    release[:3, 3] = rim_center + normal_base * release_clearance
    # The reviewed lift already clears the tabletop by 60 mm.  Raising again
    # at the banana XY can cross J4's limit in this compact workspace; retain
    # the verified lift pose as the transport start and then move directly to
    # the high box approach pose.
    transport = lift.copy()
    transforms = (
        ("place_transport", transport),
        ("place_approach", approach),
        ("place_release", release),
        ("place_retreat", approach),
    )

    data = model.createData()
    frame_id = get_end_effector_frame_id(model)
    seed = lift_joints
    placement_waypoints = []
    for name, transform in transforms:
        result = solve_ik(
            model,
            data,
            frame_id,
            pos_rot_to_se3(transform[:3, 3], transform[:3, :3]),
            seed,
            controlled_joints=6,
            position_only=False,
        )
        if not result.success:
            raise RuntimeError(f"{name} 逆运动学不可达，误差 {result.error:.6f}")
        _, actual_rotation, actual_transform = compute_fk(
            model,
            pad_q_for_model(model, result.q, controlled_joints=6),
        )
        position_error = float(
            np.linalg.norm(actual_transform[:3, 3] - transform[:3, 3])
        )
        cosine = float(
            np.clip(
                (np.trace(transform[:3, :3].T @ actual_rotation) - 1.0) * 0.5,
                -1.0,
                1.0,
            )
        )
        rotation_error_deg = float(np.degrees(np.arccos(cosine)))
        if position_error > 0.002 or rotation_error_deg > 0.5:
            raise RuntimeError(
                f"{name} IK 精度不足：{position_error*1000:.2f} mm / "
                f"{rotation_error_deg:.3f}°"
            )
        placement_waypoints.append(
            {
                "name": name,
                "base_from_tcp": transform.tolist(),
                "arm_joints_rad": result.q.tolist(),
                "ik_success": True,
                "ik_combined_error": float(result.error),
                "fk_position_error_m": position_error,
                "fk_rotation_error_deg": rotation_error_deg,
            }
        )
        seed = result.q

    plan["waypoints"].extend(placement_waypoints)
    plan["placement"] = {
        "destination_class": selected["class_name"],
        "destination_score": score,
        "box_bottom_center_base_m": bottom_center.tolist(),
        "box_rim_center_base_m": rim_center.tolist(),
        "support_normal_base": normal_base.tolist(),
        "estimated_box_height_m": box_height,
        "estimated_planar_spans_m": spans,
        "approach_above_rim_m": approach_clearance,
        "release_above_rim_m": release_clearance,
        "source_result": str(box_result_path),
    }
    plan_path.write_text(
        json.dumps(plan, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )
    return plan["placement"]


def wait_frame(viewer, path, log_path, timeout=None):
    deadline = time.monotonic() + timeout if timeout is not None else None
    while not path.exists():
        code = viewer.poll()
        if code == 0:
            return False
        if code is not None:
            lines = log_path.read_text(errors="replace").splitlines()
            raise RuntimeError(f"相机预览中断：{lines[-1] if lines else code}（{log_path}）")
        if deadline is not None and time.monotonic() >= deadline:
            raise RuntimeError("等待相机复核帧超时，请检查相机连接")
        time.sleep(0.05)
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--replay", action="store_true", help="用历史 RGB-D 帧离线重跑检测和规划")
    mode.add_argument("--live", action="store_true", help="现场拍摄并执行一次抓取")
    parser.add_argument("--payload", type=Path, help="本次相机与支架的实测负载 YAML")
    parser.add_argument("--hand-eye", type=Path, default=CAMERA / "calibration/hand_eye.yaml")
    parser.add_argument("--moveit", action="store_true", help="通过 MoveIt 规划六轴路径")
    parser.add_argument(
        "--auto-confirm", action="store_true",
        help="到达观察位且香蕉检测稳定后自动确认当前 RGB-D 帧",
    )
    parser.add_argument(
        "--control-mode", choices=("posvel", "mit"), default="posvel",
        help="用同一视觉夹点和同一抓取路径选择底层控制模式",
    )
    parser.add_argument(
        "--place-in-box", action="store_true",
        help="同一确认帧识别开放纸盒，抓取后在盒口上方释放并返回观察位",
    )
    args = parser.parse_args()
    # The numbered demo is primarily a real-arm workflow.  Keep replay as an
    # explicit opt-in, but let a plain `python .../14_*.py` start the normal
    # live POS_VEL flow.  Without --auto-confirm the operator still confirms
    # the detected banana in the camera window before any grasp motion.
    if not args.replay and not args.live:
        args.live = True
    if args.moveit:
        from WIT_commissioning.common.moveit_demo import active_demo_product
        from WIT_ros2.wit_ros2.cli import workspace_environment
        ros_environment = workspace_environment(active_demo_product())
        planner = ["/usr/bin/python3", ROOT / "WIT_ros2/wit_ros2/banana_moveit.py"]
        # 在启动相机和电机前确认规划服务和模型。
        probe = [*planner, "--check-hardware-owner"] if args.live else planner
        subprocess.run(probe, cwd=ROOT, env=ros_environment, check=True)

    import numpy as np
    from WIT_vision.graspnet.tools import Wit_Rebot_grasp_execute as arm

    product, urdf, tcp, _ = arm._active_robot()
    if (product, tcp) != ("WIT_REBOT_HT_V1", "tcp_link"):
        raise ValueError("请在 configs/active.yaml 中选择使用 tcp_link 的 Wit_Rebot_HT")
    hand_eye = args.hand_eye.expanduser().resolve()
    installation = arm._yaml(hand_eye)["installation"]
    if (installation["robot_profile"], installation["end_effector_frame"]) != (product, tcp):
        raise ValueError("手眼标定的机械臂或 TCP 与活动配置不一致")
    payload_path, payload = arm.grasp_payload(args.payload, dry_run=args.replay)
    RECORDS.mkdir(parents=True, exist_ok=True)
    directory = Path(tempfile.mkdtemp(prefix="banana_", dir=RECORDS))
    detection = directory / "banana.json"
    plan = directory / "banana.plan.json"
    box_frame = directory / "box_rgbd.npz"
    box_result = directory / "box.json"
    print(f"本次记录 {directory}", flush=True)
    web_session_id = os.environ.get("WTZN_ROS_SESSION_ID", "").strip()
    web_endpoint = os.environ.get(
        "WTZN_WEB_ENDPOINT", "http://127.0.0.1:8088"
    ).strip()
    if web_session_id:
        if args.control_mode != "posvel":
            raise ValueError("Motion Studio 终端接入当前只允许 POS_VEL 模式")
        try:
            confirmation = input(
                "现场安全确认：工作区已清空、急停可用、人员已离开运动范围。"
                "确认后直接按 Enter；输入 q 取消 > "
            ).strip().lower()
        except (KeyboardInterrupt, EOFError):
            print("\n已取消，未发送运动命令。")
            return 0
        if confirmation in {"q", "quit", "exit"}:
            print("已取消，未发送运动命令。")
            return 0
        if confirmation:
            print("未识别输入，已取消；确认时请直接按 Enter。")
            return 0

    def detect(camera_args, output, log):
        # 现场和回放使用同一模型和设备选择规则。
        result = subprocess.run(
            [GRASP / "Wit_Rebot_run.sh", VISION / "yolo/tools/Wit_Rebot_ordinary_grasp.py",
             "--target-class", "banana", "--simple-dm",
             "--support-clearance-margin", str(SUPPORT_MARGIN_M), "--yolo-device", "auto",
             "--output", output, *camera_args],
            cwd=ROOT, stdout=log, stderr=subprocess.PIPE, text=True, errors="replace",
        )
        if result.returncode:
            log = directory / "detection.stderr.log"
            log.write_text(result.stderr, encoding="utf-8")
            lines = result.stderr.strip().splitlines()
            reason = next((line for line in reversed(lines) if line.startswith("ERROR:")),
                          lines[-1] if lines else f"识别进程退出码 {result.returncode}")
            raise RuntimeError(f"香蕉视觉识别失败：{reason}\n诊断日志：{log}")
        record = json.loads(output.read_text())
        selected = record["target"]["selected"]
        if selected["class_name"] != "banana":
            raise ValueError("当前帧未选中香蕉")

        return record

    def plan_and_execute(joints, console=None, log=None, progress=None):
        # Keep the fitted-plane clearance and full robot collision sweep, but
        # use the 60 mm approach/lift distance verified for this workspace.
        result = subprocess.run([sys.executable, GRASP / "tools/Wit_Rebot_grasp_plan_preview.py",
                        "--input", detection, "--output", plan, "--hand-eye", hand_eye,
                        "--payload", payload_path, "--support-clearance-margin", str(SUPPORT_MARGIN_M),
                        "--pregrasp-distance", str(PREGRASP_DISTANCE_M),
                        "--lift-distance", str(LIFT_DISTANCE_M),
                        "--simple-dm",
                        "--joints-rad=" + ",".join(map(str, joints)), "--no-viewer"],
                       cwd=ROOT, stdout=log, stderr=log)
        if result.returncode:
            if plan.exists():
                failure = json.loads(plan.read_text())
                reason = "路径碰撞检查未通过" if failure.get("collision_rejections") else "当前夹点没有完整可达的抓取路径"
                raise RuntimeError(f"{reason}，详见 {plan}")
            raise RuntimeError(f"抓取规划进程退出（{result.returncode}），请查看本轮终端或 execution.log")
        if args.place_in_box:
            placement = _append_box_placement(
                plan,
                box_result,
                box_frame,
                hand_eye,
                settings,
            )
            status(
                "盒子放置路径完成｜盒口短边 "
                f"{placement['estimated_planar_spans_m'][0] * 1000:.0f} mm｜"
                f"盒沿高度 {placement['estimated_box_height_m'] * 1000:.0f} mm"
            )
        options = argparse.Namespace(plan=plan, control_mode=args.control_mode, grip="soft",
                                     matched_timing=False, payload=payload_path, dry_run=args.replay,
                                     confirm_unchanged_scene=args.live, auto_continue=True,
                                     pick_only=False,
                                     finish_at_observation=args.place_in_box,
                                     wait_at_observation=not args.place_in_box)
        paths = None
        if args.moveit:
            output = directory / "moveit_paths.json"
            subprocess.run([*planner, plan, output], cwd=ROOT, env=ros_environment, stdout=log, check=True)
            paths = json.loads(output.read_text())
        return arm.run_plan(options, console, moveit_paths=paths, progress=progress)

    if args.replay:
        if args.place_in_box:
            raise ValueError("放入盒子需要现场同帧确认香蕉和盒子，不能使用旧回放帧")
        old_plan = json.loads(REFERENCE.with_suffix(".plan.json").read_text())
        joints = arm._vector(old_plan["current_arm_joints_rad"], "历史拍摄姿态")
        detect(["--input", REFERENCE.with_suffix(".npz")], detection, None)
        return plan_and_execute(joints)

    terminal = sys.stdout
    terminal_log = directory / "terminal.log"

    def status(message):
        print(message, file=terminal, flush=True)
        timestamp = time.strftime("%Y-%m-%dT%H:%M:%S%z")
        with terminal_log.open("a", encoding="utf-8") as stream:
            stream.write(f"{timestamp} {message}\n")

    stages = {
        "pregrasp": "前往香蕉上方", "grasp": "沿接近方向下降",
        "gripper": "J7 软夹，检查是否夹住", "lift": "已检测到接触，抬起",
        "replace": "原处放回", "retreat": "松爪后撤",
        "observation return": "返回准备抓取点",
        "place transport": "已夹住香蕉，正在盒口上方运输",
        "place approach": "正在移动到盒口中心上方",
        "place release": "正在下降到安全释放高度",
        "place retreat": "香蕉已释放，夹爪正在向上撤离",
        "placement observation return": "正在返回准备抓取点",
        "placement ready hold": "已回到准备抓取点，保持使能并等待安全回零确认",
        "pick-only hold": "已抬升，等待人工托住香蕉后松爪",
        "pick-only retreat": "已在抬升位松爪，机械臂后撤",
        "carry retreat": "保持夹持并撤离物体区域",
        "ready hold": "已回到准备抓取点，等待输入 1 或 2",
        "replace pregrasp": "正在返回物体上方",
        "replace retreat": "物体已放回，机械臂正在后撤",
        "replace observation return": "正在返回准备抓取点，随后回零",
        "observation": "恢复拍摄姿态",
    }
    def show_stage(label):
        if viewer.poll() is not None:
            raise RuntimeError(f"实时相机已关闭，抓取中止。详情见 {view_log}")
        status(stages[label])

    # Timing belongs to the shared commissioning console.  Keep it identical
    # between POS_VEL and MIT so the comparison changes only the controller.
    # Endpoint settling is controller-specific. In particular, MIT needs
    # enough time for its bounded hold integral to remove loaded-axis error;
    # applying POS_VEL's shorter timeout made smooth MIT motions fail the
    # final grasp-pose acceptance gate.
    _, controller = arm.active_controller(args.control_mode)
    timing = controller["grasp_motion"]["timing"]
    settings = arm._yaml(arm.CONFIG)
    ready = arm._vector(settings["banana_demo"]["observation_joints_rad"], "观察位")
    sweep = arm.CollisionSweep(urdf, {}, payload, settings["execution"], 0.100)
    free_limits = arm._grasp_motion_limits(args.control_mode)["free"]
    view_log = directory / "camera.log"
    status(
        "香蕉抓取" + ("并放入盒子" if args.place_in_box else "")
        + "｜拖动标题栏移动窗口，拖动边缘调整大小，按 F 切换全屏。"
        "黄框显示香蕉和置信度，红色准星是夹点。"
    )
    status(
        "实机模式：清空路径并托住机械臂。相机就绪后自动到示教观察位；"
        + ("红色准星稳定后自动抓取。" if args.auto_confirm
           else "红色准星出现后，按 Enter 抓香蕉，按 Esc 取消。")
    )
    confirmed = directory / "confirmed_rgbd.npz"
    web_context = (
        arm.motion_studio_grasp_session(web_session_id, web_endpoint, directory)
        if web_session_id else nullcontext(None)
    )
    with web_context as web_console, view_log.open("w") as camera_log, (
        directory / "execution.log"
    ).open("w", buffering=1) as log:
        viewer_command = [
            GRASP / "Wit_Rebot_run.sh",
            VISION / "yolo/tools/Wit_Rebot_banana_preview.py",
            directory,
            installation["camera_serial"],
        ]
        if args.auto_confirm:
            viewer_command.append("--auto-confirm")
        if web_session_id:
            viewer_command.extend(["--web-stream", str(directory / "preview.jpg")])
        if args.place_in_box:
            viewer_command.extend(
                ["--destination-class", settings["banana_to_box_demo"]["destination_class"]]
            )
        viewer = subprocess.Popen(
            viewer_command, cwd=ROOT, stdout=camera_log, stderr=camera_log
        )
        try:
            if not wait_frame(viewer, directory / "camera.ready", view_log, timeout=90):
                status("已取消。")
                return 0
            console_context = (
                nullcontext(web_console)
                if web_console is not None
                else arm.grasp_console(args.control_mode, payload_path, timing=timing)
            )
            with redirect_stdout(log), console_context as console:
                current = arm._read_console_joints(console)
                if viewer.poll() is not None:
                    status("相机已关闭，本次取消。")
                    return 0
                # At the mechanically folded home pose, tiny encoder offsets
                # can produce a sub-millimetre link2/link5 mesh overlap.  Only
                # the first sample may escape that shallow boundary; every
                # subsequent sample remains a strict collision check.
                start_escape_tolerance_m = 0.0005
                sweep.check(
                    [current, ready],
                    initial_penetration_tolerance_m=start_escape_tolerance_m,
                )
                if np.max(np.abs(current - ready)) > 0.002:
                    status("正在前往示教观察位。")
                    arm._send_arm(console, ready, "camera observation", model=sweep.model, tcp_frame=tcp,
                                  collision=sweep, start_joints=current, motion_limits=free_limits,
                                  # This pose only frames the camera.  The
                                  # planner uses the measured joints captured
                                  # with the RGB-D frame, so a compliant MIT
                                  # hold need not match the taught view as
                                  # tightly as a grasp/contact waypoint.
                                  position_limit_mm=15.0, joint_limit_rad=0.050,
                                  orientation_limit_rad=0.050,
                                  initial_penetration_tolerance_m=
                                  start_escape_tolerance_m)
                (directory / "observation.ready").touch()
                status(
                    "已到示教观察位。"
                    + ("等待稳定识别后自动抓取。" if args.auto_confirm
                       else (
                           "请在右侧视觉面板核对香蕉框和红色准星，"
                           "然后在本终端按 Enter 抓取。"
                           if web_session_id
                           else "确认红色准星对准香蕉后，在画面按 Enter 抓取。"
                       ))
                )
                if web_session_id and not args.auto_confirm:
                    input()
                    (directory / "confirm.request").touch()
                if not wait_frame(viewer, confirmed, view_log):
                    status("已取消，正在受控退出。")
                    return 0
                status("已锁定当前 RGB-D 帧，正在计算三维夹点。")
                first = detect(["--input", confirmed], directory / "confirmed.json", log)
                if args.place_in_box:
                    destination_class = str(
                        settings["banana_to_box_demo"]["destination_class"]
                    )
                    _destination_frame(confirmed, box_frame)
                    box_process = subprocess.run(
                        [
                            GRASP / "Wit_Rebot_run.sh",
                            VISION / "yolo/tools/Wit_Rebot_ordinary_grasp.py",
                            "--target-class", destination_class,
                            "--simple-dm",
                            "--surface-height-fraction", "0.5",
                            "--target-enclosure-fraction", "0.5",
                            "--fingertip-to-pinch-center-m", "0",
                            "--support-clearance-margin", "0",
                            "--yolo-device", "auto",
                            "--input", box_frame,
                            "--output", box_result,
                        ],
                        cwd=ROOT,
                        stdout=log,
                        stderr=log,
                    )
                    if box_process.returncode:
                        raise RuntimeError(
                            f"盒子三维定位失败，请查看 {directory / 'execution.log'}"
                        )
                if viewer.poll() is not None:
                    raise RuntimeError("相机预览已关闭，本次取消")
                # The preview only enables Enter after the arm is settled and
                # saves the exact unannotated frame shown to the operator.  A
                # second camera capture and a second complete YOLO process used
                # to add about four seconds while providing no new grasp data.
                # Execute the confirmed frame directly, like the simple DM demo.
                after = arm._read_console_joints(console)
                detection.write_text(
                    (directory / "confirmed.json").read_text(encoding="utf-8"),
                    encoding="utf-8",
                )
                shutil.copyfile(
                    directory / "confirmed.npz",
                    detection.with_suffix(".npz"),
                )
                if viewer.poll() is not None:
                    raise RuntimeError("相机预览已关闭，本次取消")
                status(
                    f"三维夹点完成｜夹取高度 "
                    f"{first['statistics']['planned_tcp_height_over_support_m']*1000:.1f} mm｜"
                    "正在检查路径"
                )
                try:
                    code = plan_and_execute(after, console, log, show_stage)
                finally:
                    status("正在受控结束本次抓取。")
            if code == 0:
                status("抓取流程已完成。")
                if web_console is not None:
                    web_console.mark_completed()
            return code
        except BaseException as error:
            status(f"本轮异常：{type(error).__name__}: {error}")
            raise
        finally:
            (directory / "preview.stop").touch()
            try:
                viewer.wait(timeout=5)
            except subprocess.TimeoutExpired:
                viewer.terminate()
                viewer.wait()


if __name__ == "__main__":
    try:
        _ensure_runtime_python()
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130)
    except (EOFError, OSError, RuntimeError, ValueError, KeyError, subprocess.CalledProcessError) as error:
        raise SystemExit(f"香蕉抓取停止：{error}")
