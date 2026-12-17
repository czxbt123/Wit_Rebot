#!/usr/bin/env python3
"""用当前 RGB-D 相机在观察位识别香蕉，以指尖 TCP 软夹取。"""

import argparse
from contextlib import ExitStack, redirect_stdout
from functools import partial
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
VISION = ROOT / "WIT_vision"
GRASP = VISION / "graspnet"
RECORDS = GRASP / "records"
REFERENCE = RECORDS / "ordinary_grasp_20261201_134049"

from WIT_tasks.backends import Backend, PORTS, load_record
from WIT_tasks.placement import _destination_frame
from WIT_tasks import planning
from WIT_commissioning.common.camera_selection import (
    probe_selected_camera_identity,
    require_calibration_serial,
    selected_ht_camera,
    verify_selected_camera_usb,
)


def choose_control_mode() -> str:
    print("请选择控制模式：")
    print("  1：POS_VEL（推荐，当前抓取定位更准）")
    print("  2：MIT（运动更柔顺）")
    while True:
        answer = input("输入 1 或 2 > ").strip().lower()
        if answer in {"1", "posvel", "pos_vel"}:
            return "posvel"
        if answer in {"2", "mit"}:
            return "mit"
        print("输入无效，请输入 1 或 2。")


def _stop_viewer(viewer, directory):
    (directory / "preview.stop").touch()
    try:
        viewer.wait(timeout=5)
    except subprocess.TimeoutExpired:
        viewer.terminate()
        try:
            viewer.wait(timeout=2)
        except subprocess.TimeoutExpired:
            viewer.kill()
            viewer.wait()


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


def main(number, argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--backend", choices=("real", "preview", *PORTS), help="指定预览、仿真或实机后端")
    parser.add_argument("--record", type=Path, help="离线复用 banana_* 目录中的检测结果，重新规划和验碰")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--replay", action="store_true", help="用历史 RGB-D 帧离线重跑检测和规划")
    mode.add_argument("--live", action="store_true", help="现场拍摄并执行一次抓取")
    parser.add_argument("--payload", type=Path, help="本次相机与支架的实测负载 YAML")
    parser.add_argument("--hand-eye", type=Path, help="当前相机的手眼标定文件")
    parser.add_argument("--moveit", action="store_true", help="通过 MoveIt 规划六轴路径")
    parser.add_argument(
        "--auto-confirm", action="store_true",
        help="到达观察位且香蕉检测稳定后自动确认当前 RGB-D 帧",
    )
    parser.add_argument(
        "--control-mode", choices=("posvel", "mit"), default=None,
        help="用同一视觉夹点和同一抓取路径选择底层控制模式",
    )
    parser.add_argument(
        "--place-in-box", action="store_true",
        help="同一确认帧识别开放纸盒，抓取后在盒口上方释放并返回观察位",
    )
    parser.add_argument(
        "--graspnet", action="store_true",
        help="使用 GraspNet 生成六自由度候选；默认使用普通局部几何抓取",
    )
    args = parser.parse_args(argv)
    from WIT_vision.wit_vision.runtime import require_standalone_grasp

    require_standalone_grasp()
    backend = Backend.select(args.backend, live=args.live, replay=args.replay, record=args.record)
    rerun = args.replay
    args.live = backend.name == "real"
    args.replay = not args.live
    args.graspnet |= number in (17, 18)
    args.place_in_box |= number in (16, 18)
    if number in (17, 18) and args.control_mode == "mit":
        parser.error("17 和 18 使用 POS_VEL")
    if not args.control_mode:
        args.control_mode = choose_control_mode() if number == 16 and args.live else "posvel"
    if args.live and os.environ.get("WIT_SIMULATOR_ENDPOINT"):
        parser.error("实机模式下不允许残留 WIT_SIMULATOR_ENDPOINT")
    if args.replay and not args.record and (not rerun or args.place_in_box):
        parser.error("请使用 --record 指定本次离线规划的 banana_* 记录目录")
    camera = selected_ht_camera()
    camera_root = camera.root
    vision_environment = {**os.environ, "WIT_CAMERA_ROOT": str(camera_root)}
    if args.hand_eye is None:
        args.hand_eye = camera_root / "calibration/hand_eye.yaml"
    usb_device = None
    camera_identity = None
    if args.live:
        usb_device = verify_selected_camera_usb(camera)
        camera_identity = probe_selected_camera_identity(camera)
        print(
            "活动相机："
            f"{camera.model}，SDK序列号={camera_identity.serial}，"
            f"USB={usb_device.speed_mbps or '未知'} Mbps",
            flush=True,
        )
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
    try:
        hand_eye_document = (
            require_calibration_serial(hand_eye, camera_identity.serial, "手眼外参")
            if camera_identity is not None
            else arm._yaml(hand_eye)
        )
    except RuntimeError as error:
        raise RuntimeError(
            f"{error}\n请先运行15号手眼标定 Demo，并在验收通过后使用 --promote。"
        ) from error
    if not hand_eye_document.get("calibrated", True) or "selected" not in hand_eye_document:
        raise RuntimeError(
            f"{camera.model} 尚未完成手眼标定；请先运行15号标定Demo并使用 --promote"
        )
    intrinsics = camera_root / "calibration/intrinsics.yaml"
    if not intrinsics.is_file():
        raise RuntimeError(
            f"{camera.model} 尚未生成彩色内参；请先导出设备出厂内参"
        )
    if camera_identity is not None:
        try:
            require_calibration_serial(
                intrinsics, camera_identity.serial, "彩色内参"
            )
            require_calibration_serial(
                camera_root / "calibration/factory_rgbd.yaml",
                camera_identity.serial,
                "RGB-D出厂标定",
            )
        except RuntimeError as error:
            raise RuntimeError(
                f"{error}\n请先运行15号手眼标定 Demo，让程序从当前实机导出标定。"
            ) from error
    installation = hand_eye_document["installation"]
    if (installation["robot_profile"], installation["end_effector_frame"]) != (product, tcp):
        raise ValueError("手眼标定的机械臂或 TCP 与活动配置不一致")
    payload_path, payload = arm.grasp_payload(args.payload, dry_run=args.replay)
    RECORDS.mkdir(parents=True, exist_ok=True)
    directory = Path(tempfile.mkdtemp(prefix="banana_", dir=RECORDS))
    detection = directory / "banana.json"
    box_frame = directory / "box_rgbd.npz"
    box_result = directory / "box.json"
    print(f"后端 {backend.name}｜本次记录 {directory}", flush=True)
    terminal = sys.stdout

    def status(message):
        print(message, file=terminal, flush=True)

    adaptive_args = ["--adaptive-context"] if number == 18 else []
    detect = partial(planning.detect, graspnet=args.graspnet,
                     vision_environment=vision_environment, directory=directory)
    settings = arm._yaml(arm.CONFIG)

    def plan_and_execute(joints, console=None, log=None, progress=None):
        plan = planning.plan_scene(
            directory, joints, hand_eye=hand_eye, payload_path=payload_path,
            vision_environment=vision_environment, settings=settings, graspnet=args.graspnet,
            place=args.place_in_box, review_candidates=args.live and not args.auto_confirm,
            status=status, log=log,
        )
        options = argparse.Namespace(plan=plan, control_mode=args.control_mode, grip="soft",
                                     matched_timing=False, payload=payload_path, dry_run=backend.name == 'preview',
                                     simulator=backend.simulator,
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
        if args.record:
            raw = load_record(args.record, directory, hand_eye=hand_eye, graspnet=args.graspnet,
                              place=args.place_in_box, rerun=rerun)
            frame = args.record.expanduser().resolve() / "confirmed_rgbd.npz"
        else:
            # Legacy --replay accepts the original flat recording layout.
            old_plan = json.loads(REFERENCE.with_suffix(".plan.json").read_text())
            raw = old_plan["current_arm_joints_rad"]
            frame = REFERENCE.with_suffix(".npz")
        joints = arm._vector(raw, "历史拍摄姿态")
        if rerun:
            if not frame.is_file():
                raise ValueError("没有找到历史 RGB-D 帧，请使用 --record 指定完整记录目录")
            detect(["--input", frame, *adaptive_args], detection, None)
        return plan_and_execute(joints)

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
        status(stages[label])

    # Timing belongs to the shared commissioning console.  Keep it identical
    # between POS_VEL and MIT so the comparison changes only the controller.
    # Endpoint settling is controller-specific. In particular, MIT needs
    # enough time for its bounded hold integral to remove loaded-axis error;
    # applying POS_VEL's shorter timeout made smooth MIT motions fail the
    # final grasp-pose acceptance gate.
    _, controller = arm.active_controller(args.control_mode)
    timing = controller["grasp_motion"]["timing"]
    ready = arm._vector(settings["banana_demo"]["observation_joints_rad"], "观察位")
    sweep = arm.CollisionSweep(urdf, {}, payload, settings["execution"], 0.100)
    free_limits = arm._grasp_motion_limits(args.control_mode)["free"]
    view_log = directory / "camera.log"
    status(
        ("GraspNet 香蕉抓取" if args.graspnet else "香蕉抓取")
        + ("并放入盒子" if args.place_in_box else "")
        + "｜拖动标题栏移动窗口，拖动边缘调整大小，按 F 切换全屏。"
        "黄框显示香蕉和置信度，红色准星是夹点。"
    )
    status(
        "实机模式：清空路径并托住机械臂。相机就绪后自动到示教观察位；"
        + ("红色准星稳定后自动抓取。" if args.auto_confirm
           else "红色准星出现后，在相机窗口或当前终端按 Enter 抓香蕉，"
                "按 Esc 或在终端输入 q 取消。")
    )
    confirmed = directory / "confirmed_rgbd.npz"
    with view_log.open("w") as camera_log, (directory / "execution.log").open("w", buffering=1) as log:
        viewer_command = [
            camera_root / "Wit_Rebot_run.sh",
            VISION / "yolo/tools/Wit_Rebot_banana_preview.py",
            directory,
            camera_identity.serial
            if camera_identity is not None
            else installation["camera_serial"],
        ]
        if args.auto_confirm:
            viewer_command.append("--auto-confirm")
        if args.place_in_box:
            viewer_command.extend(
                ["--destination-class", settings["banana_to_box_demo"]["destination_class"]]
            )
        if args.graspnet and not args.auto_confirm:
            vision_environment["WIT_BANANA_SPLIT_VIEW"] = "1"
        with ExitStack() as control_stack:
            viewer = subprocess.Popen(
                viewer_command, cwd=ROOT, env=vision_environment,
                stdout=camera_log, stderr=camera_log
            )
            # ExitStack closes the controller before the live preview.
            control_stack.callback(_stop_viewer, viewer, directory)
            if not wait_frame(viewer, directory / "camera.ready", view_log, timeout=90):
                status("已取消。")
                return 0
            if args.graspnet:
                status("后台加载 GraspNet，确认后只计算锁定的 RGB-D 帧。")
                infer_confirmed = control_stack.enter_context(
                    planning.preload_graspnet(
                        confirmed, directory / "confirmed.json", log, vision_environment,
                        extra_args=adaptive_args,
                    )
                )
            with redirect_stdout(log):
                console = control_stack.enter_context(
                    arm.grasp_console(args.control_mode, payload_path, timing=timing)
                )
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
                       else "确认红色准星对准香蕉后，在相机窗口或当前终端"
                            "按 Enter 抓取。")
                )
                if not wait_frame(viewer, confirmed, view_log):
                    status("已取消，正在受控退出。")
                    return 0
                status("实时画面继续显示。确认后 Q/Esc 在相机窗口只关闭预览，终端 Ctrl+C 请求受控退出。")
                if args.graspnet:
                    status(
                        "已锁定当前 RGB-D 帧，正在运行 GraspNet。"
                        + ("" if args.auto_confirm else
                           "候选将先经过整机 IK 与完整路径碰撞检查，"
                           "通过后才显示绿色三维姿态。")
                    )
                    first = infer_confirmed()
                else:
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
                            "--target-role", "destination",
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
                        env=vision_environment,
                        stdout=log,
                        stderr=log,
                    )
                    if box_process.returncode:
                        raise RuntimeError(
                            f"盒子三维定位失败，请查看 {directory / 'execution.log'}"
                        )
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
                # Subsequent frames are for display only. Never replace the
                # confirmed scene during review, execution or the return.
                if args.graspnet:
                    candidates = first["frames"]["color_optical_frame"]
                    scales = first["statistics"].get("scales", [])
                    if scales:
                        status("GraspNet 推理半径及有效候选数｜" + "，".join(
                            f"{item['radius_m']*1000:.0f} mm / {item['after_support_constraints']} 个"
                            for item in scales
                        ))
                    top = candidates[0]
                    status(
                        f"GraspNet 完成｜局部点云候选 {len(candidates)} 个｜"
                        f"最高分 {top['score']:.3f}｜"
                        f"建议开度 {top['width_m']*1000:.1f} mm｜"
                        "正在检查整机路径"
                    )
                else:
                    object_height_m = first["statistics"].get(
                        "estimated_object_height_m",
                        first["statistics"]["measured_target_height_m"],
                    )
                    grasp_height_from_object_bottom_m = (
                        first["statistics"]["planned_pinch_height_over_support_m"]
                        - first["statistics"].get(
                            "target_local_support_height_over_plane_m", 0.0
                        )
                    )
                    status(
                        f"三维夹点完成｜夹取处估计厚度 {object_height_m*1000:.1f} mm｜"
                        f"夹取位置 {grasp_height_from_object_bottom_m*1000:.1f} mm"
                        "（距物体底部）｜"
                        "正在检查路径"
                    )
                try:
                    code = plan_and_execute(after, console, log, show_stage)
                finally:
                    status("正在受控结束本次抓取。")
            if code == 0:
                status("抓取流程已完成。")
            return code


def cli(number, argv=None):
    try:
        return main(number, argv)
    except KeyboardInterrupt:
        raise SystemExit(130)
    except (EOFError, OSError, RuntimeError, ValueError, KeyError, subprocess.CalledProcessError) as error:
        raise SystemExit(f"香蕉抓取停止：{error}")
