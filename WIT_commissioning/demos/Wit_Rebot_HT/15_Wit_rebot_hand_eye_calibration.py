#!/usr/bin/env python3
"""Wit_Rebot_HT 当前所选相机的一键 Eye-in-Hand 手眼标定 Demo。"""

from __future__ import annotations

import argparse
from datetime import datetime
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[3]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import yaml

from WIT_commissioning.common.camera_selection import (
    CameraSelection,
    probe_selected_camera_identity,
    require_calibration_serial,
    selected_ht_camera,
    verify_selected_camera_usb,
)

ACTIVE_CONFIG = ROOT / "configs/active.yaml"
DEFAULT_PLAN = Path(__file__).resolve().parent / "config/hand_eye_25_pose.yaml"


def _load_yaml(path: Path) -> dict:
    value = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    if not isinstance(value, dict):
        raise ValueError(f"YAML 顶层必须是映射：{path}")
    return value


def _preflight(
    plan_path: Path, camera: CameraSelection
) -> tuple[dict, dict, dict]:
    camera_run = camera.root / "Wit_Rebot_run.sh"
    active_hand_eye = camera.root / "calibration/hand_eye.yaml"
    board = camera.root / "calibration/board.yaml"
    intrinsics = camera.root / "calibration/intrinsics.yaml"
    required = (
        ACTIVE_CONFIG,
        active_hand_eye,
        board,
        intrinsics,
        camera_run,
        plan_path,
    )
    missing = [str(path) for path in required if not path.exists()]
    if missing:
        raise FileNotFoundError("缺少标定依赖：\n  " + "\n  ".join(missing))

    active = _load_yaml(ACTIVE_CONFIG)
    if active.get("product") != "WIT_REBOT_HT_V1":
        raise RuntimeError(
            "请先在 configs/active.yaml 选择 product: WIT_REBOT_HT_V1"
        )

    current = _load_yaml(active_hand_eye)
    installation = current.get("installation") or {}
    expected = (active["product"], "tcp_link")
    actual = (
        installation.get("robot_profile"),
        installation.get("end_effector_frame"),
    )
    if actual != expected:
        raise RuntimeError(
            "当前手眼文件与 Wit_Rebot_HT/tcp_link 不匹配："
            f"期望 {expected}，实际 {actual}"
        )

    plan = _load_yaml(plan_path)
    poses = plan.get("poses")
    if plan.get("mode") != "full" or not isinstance(poses, list):
        raise ValueError("标定轨迹必须是包含 poses 的 full plan")
    captures = sum(bool(pose.get("capture")) for pose in poses)
    if captures < 8:
        raise ValueError(f"有效拍摄位不足：{captures}")
    return active, current, plan


def _stream(command: list[str | Path], log_path: Path | None = None) -> None:
    rendered = [str(item) for item in command]
    log = None
    try:
        if log_path is not None:
            log_path.parent.mkdir(parents=True, exist_ok=True)
            log = log_path.open("w", encoding="utf-8")
            log.write("$ " + " ".join(rendered) + "\n\n")
        process = subprocess.Popen(
            rendered,
            cwd=ROOT,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            errors="replace",
            bufsize=1,
        )
        assert process.stdout is not None
        for line in process.stdout:
            print(line, end="", flush=True)
            if log is not None:
                log.write(line)
        code = process.wait()
        if code:
            raise subprocess.CalledProcessError(code, rendered)
    finally:
        if log is not None:
            log.close()


def _capture_text(command: list[str | Path], log_path: Path) -> int:
    rendered = [str(item) for item in command]
    result = subprocess.run(
        rendered,
        cwd=ROOT,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        errors="replace",
        check=False,
    )
    text = "$ " + " ".join(rendered) + "\n\n" + result.stdout
    log_path.write_text(text, encoding="utf-8")
    print(result.stdout, end="", flush=True)
    return result.returncode


def _write_candidate_metadata(
    candidate_path: Path,
    current: dict,
    camera_model: str,
    camera_serial: str,
) -> dict:
    candidate = _load_yaml(candidate_path)
    installation = current.get("installation")
    if not isinstance(installation, dict):
        raise ValueError("当前 hand_eye.yaml 缺少 installation 元数据")
    installation = dict(installation)
    installation["camera_model"] = camera_model
    installation["camera_serial"] = camera_serial
    installation["note"] = (
        "Per-device calibration; rerun demo 15 after moving or replacing the camera."
    )
    candidate["installation"] = installation
    candidate["calibrated"] = True
    candidate_path.write_text(
        yaml.safe_dump(candidate, sort_keys=False), encoding="utf-8"
    )
    return candidate


def _write_report(
    report_path: Path,
    *,
    candidate: dict,
    control_mode: str,
    plan: dict,
    validation_passed: bool,
    promoted: bool,
    translation_limit_mm: float,
    rotation_limit_deg: float,
) -> None:
    selected = candidate["selected"]
    metrics = selected["metrics"]
    sample_filter = candidate.get("sample_filter") or {}
    automatic_filter = sample_filter.get("automatic_outlier_rejection") or {}
    auto_excluded = automatic_filter.get("excluded_one_based_indices") or []
    translation_mm = float(metrics["static_board_translation_rms_m"]) * 1000.0
    rotation_deg = float(metrics["static_board_rotation_rms_deg"])
    poses = plan["poses"]
    captures = sum(bool(pose.get("capture")) for pose in poses)
    status = "PASS" if validation_passed else "FAIL"
    lines = [
        "# Wit_Rebot_HT 手眼标定报告",
        "",
        f"- 状态：**{status}**",
        f"- 控制模式：`{control_mode.upper()}`",
        f"- 求解方法：`{selected['method']}`",
        f"- 有效样本：`{selected['sample_count']}` / 计划 `{captures}`",
        f"- 自动排除异常姿态：`{auto_excluded if auto_excluded else '无'}`",
        f"- 标定姿态：`{len(poses)}`（无插值过渡姿态）",
        f"- 静态标定板平移 RMS：`{translation_mm:.3f} mm`",
        f"- 静态标定板旋转 RMS：`{rotation_deg:.4f}°`",
        f"- 验收门限：`≤ {translation_limit_mm:g} mm`、`≤ {rotation_limit_deg:g}°`",
        f"- 已写入正式外参：`{'是' if promoted else '否'}`",
        "",
        "## 文件",
        "",
        f"- `dataset.json`：本轮 {selected['sample_count']} 个有效相机/机械臂同步样本",
        "- `images/`：本轮彩色图与深度图",
        "- `hand_eye_candidate.yaml`：本轮候选手眼外参",
        "- `capture.log`：ChArUco 采集日志",
        "- `execute.log`：自动运动日志",
        "- `solve.log`：五种 OpenCV 手眼算法求解日志",
        "- `validate.log`：独立验收日志",
        "",
        (
            "> 本轮候选结果已通过验收并写入正式外参。"
            if promoted
            else "> 未使用 `--promote` 时，正式的 `calibration/hand_eye.yaml` 不会改变。"
        ),
        "",
    ]
    report_path.write_text("\n".join(lines), encoding="utf-8")


def _promote(
    candidate_path: Path,
    run_dir: Path,
    candidate: dict,
    active_hand_eye: Path,
) -> None:
    backup = run_dir / "hand_eye_before_promotion.yaml"
    shutil.copy2(active_hand_eye, backup)
    candidate["promotion"] = {
        "promoted_local": datetime.now().astimezone().isoformat(),
        "source": str(candidate_path),
        "backup": str(backup),
        "reason": "Wit_Rebot_HT numbered hand-eye demo passed acceptance thresholds",
    }
    candidate_path.write_text(
        yaml.safe_dump(candidate, sort_keys=False), encoding="utf-8"
    )
    shutil.copy2(candidate_path, active_hand_eye)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--control-mode",
        choices=("posvel", "mit"),
        help="采集时的机械臂控制模式；不指定时显示数字选择菜单",
    )
    parser.add_argument("--plan", type=Path, default=DEFAULT_PLAN)
    parser.add_argument(
        "--output",
        type=Path,
        help="本轮记录目录；不指定时自动创建带时间戳的目录",
    )
    parser.add_argument("--resume", action="store_true", help="从指定记录目录续采")
    parser.add_argument("--dry-run", action="store_true", help="只检查配置和轨迹，不连接实机")
    parser.add_argument(
        "--promote",
        action="store_true",
        help="验收通过后备份并替换正式 hand_eye.yaml",
    )
    parser.add_argument("--motion-velocity-limit", type=float, default=1.0)
    parser.add_argument("--move-duration-s", type=float, default=1.0)
    parser.add_argument("--maximum-reprojection-error", type=float, default=1.0)
    parser.add_argument(
        "--no-auto-exclude-outliers",
        action="store_true",
        help="关闭默认的静态标定板残差异常姿态自动剔除",
    )
    parser.add_argument("--maximum-translation-rms-mm", type=float, default=8.0)
    parser.add_argument("--maximum-rotation-rms-deg", type=float, default=1.0)
    args = parser.parse_args()

    if args.control_mode is None:
        print("请选择手眼标定控制模式：")
        print("  1：POS_VEL（当前实测定位精度更高，推荐）")
        print("  2：MIT（运动更柔顺）")
        selection = input("请选择 [1/2] > ").strip()
        modes = {"1": "posvel", "2": "mit"}
        if selection not in modes:
            parser.error("控制模式只能输入 1 或 2")
        args.control_mode = modes[selection]

    if args.promote and args.dry_run:
        parser.error("--promote 不能与 --dry-run 同时使用")
    if args.resume and args.output is None:
        parser.error("--resume 必须同时指定已有的 --output 目录")
    if args.motion_velocity_limit <= 0 or args.move_duration_s <= 0:
        parser.error("运动速度和时长必须为正数")

    camera = selected_ht_camera()
    camera_run = camera.root / "Wit_Rebot_run.sh"
    active_hand_eye = camera.root / "calibration/hand_eye.yaml"
    default_records = camera.root / "records/calibration/hand_eye_demo"
    plan_path = args.plan.expanduser().resolve()
    _, current, plan = _preflight(plan_path, camera)
    poses = plan["poses"]
    captures = sum(bool(pose.get("capture")) for pose in poses)
    print("Wit_Rebot_HT Eye-in-Hand 手眼标定", flush=True)
    print(f"相机：{camera.model}（{camera.root}）", flush=True)
    print(f"轨迹：{len(poses)} 个运动节点 / {captures} 个拍摄位", flush=True)
    print(f"控制：{args.control_mode.upper()}，关节限速 {args.motion_velocity_limit:g} rad/s", flush=True)
    print("要求：CC200-15-11.25 标定板必须固定不动；清空路径并准备断电。", flush=True)

    execute_base: list[str | Path] = [
        camera_run,
        camera.root / "tools/Wit_Rebot_hand_eye_execute.py",
        "--control-mode",
        args.control_mode,
        "--motion-velocity-limit",
        str(args.motion_velocity_limit),
        "--move-duration-s",
        str(args.move_duration_s),
        "--capture-timeout",
        "6",
        "--skip-missed-captures",
        "--minimum-final-samples",
        "8",
        "--maximum-adjacent-step",
        "2.0",
        "--continuous-capture",
    ]
    if args.dry_run:
        _stream([*execute_base, "--plan", plan_path, "--dry-run"])
        print("检查通过：未使能电机、未打开相机、未修改正式外参。")
        return 0

    usb_device = verify_selected_camera_usb(camera)
    camera_identity = probe_selected_camera_identity(camera)
    print(
        "相机USB检查通过："
        f"{usb_device.product or camera.model}，SDK序列号={camera_identity.serial}，"
        f"USB描述符={usb_device.serial or '未知'}，"
        f"速度={usb_device.speed_mbps or '未知'} Mbps",
        flush=True,
    )
    intrinsics_path = camera.root / "calibration/intrinsics.yaml"
    try:
        require_calibration_serial(
            intrinsics_path, camera_identity.serial, "彩色内参"
        )
    except RuntimeError as identity_error:
        exporter = camera.root / "tools/Wit_Rebot_export_factory_calibration.py"
        print(
            f"检测到新相机或旧内参身份不匹配：{identity_error}\n"
            "正在从当前实机导出出厂 RGB-D 标定；此阶段不会启动机械臂。",
            flush=True,
        )
        _stream([camera_run, exporter])
        try:
            require_calibration_serial(
                intrinsics_path, camera_identity.serial, "彩色内参"
            )
        except RuntimeError as export_error:
            raise RuntimeError(
                f"自动导出后仍无法获得当前实机内参：{export_error}\n"
                "该型号可能不提供有效彩色出厂内参，请先完成 ChArUco 内参标定。"
            ) from export_error

    run_dir = (
        args.output.expanduser().resolve()
        if args.output is not None
        else default_records / datetime.now().astimezone().strftime("%Y%m%d_%H%M%S")
    )
    if run_dir.exists() and not args.resume:
        raise FileExistsError(f"记录目录已存在：{run_dir}")
    run_dir.mkdir(parents=True, exist_ok=True)
    stored_plan = run_dir / "plan.yaml"
    if not stored_plan.exists():
        shutil.copy2(plan_path, stored_plan)

    execute = [
        *execute_base,
        "--plan",
        stored_plan,
        "--dataset",
        run_dir / "dataset.json",
        "--capture-log",
        run_dir / "capture.log",
    ]
    if args.resume:
        execute.append("--resume")
    print(f"本轮记录：{run_dir}", flush=True)
    try:
        _stream(execute, run_dir / "execute.log")
    except subprocess.CalledProcessError as exc:
        print(f"标定执行失败，未进入求解。详情见 {run_dir / 'execute.log'}", file=sys.stderr)
        return exc.returncode if exc.returncode > 0 else 1

    candidate_path = run_dir / "hand_eye_candidate.yaml"
    solve = [
        camera_run,
        camera.root / "tools/Wit_Rebot_hand_eye_solve.py",
        "--manifest",
        run_dir / "dataset.json",
        "--maximum-reprojection-error",
        str(args.maximum_reprojection_error),
        "--output",
        candidate_path,
    ]
    if not args.no_auto_exclude_outliers:
        solve.append("--auto-exclude-outliers")
    _stream(solve, run_dir / "solve.log")
    candidate = _write_candidate_metadata(
        candidate_path,
        current,
        camera.model,
        camera_identity.serial,
    )

    validate = [
        camera_run,
        camera.root / "tools/Wit_Rebot_hand_eye_validate.py",
        "--result",
        candidate_path,
        "--maximum-translation-rms-mm",
        str(args.maximum_translation_rms_mm),
        "--maximum-rotation-rms-deg",
        str(args.maximum_rotation_rms_deg),
    ]
    validation_code = _capture_text(validate, run_dir / "validate.log")
    validation_passed = validation_code == 0
    promoted = False
    if args.promote:
        if not validation_passed:
            print("验收未通过，拒绝覆盖正式手眼外参。", file=sys.stderr)
        else:
            _promote(candidate_path, run_dir, candidate, active_hand_eye)
            promoted = True
            print(f"正式外参已更新：{active_hand_eye}", flush=True)

    _write_report(
        run_dir / "REPORT.md",
        candidate=candidate,
        control_mode=args.control_mode,
        plan=plan,
        validation_passed=validation_passed,
        promoted=promoted,
        translation_limit_mm=args.maximum_translation_rms_mm,
        rotation_limit_deg=args.maximum_rotation_rms_deg,
    )
    print(f"标定报告：{run_dir / 'REPORT.md'}", flush=True)
    return 0 if validation_passed else 4


if __name__ == "__main__":
    raise SystemExit(main())
