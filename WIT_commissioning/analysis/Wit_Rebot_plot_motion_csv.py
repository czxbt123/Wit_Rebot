#!/usr/bin/env python3
"""Plot commanded and measured robot motion from a witd CSV log.

The script accepts both kinematics logs and gravity-compensation logs:

* Kinematics logs: joint target, final command, measured joint position and TCP.
* Gravity logs: measured joint position (J1-J7), without a commanded target.

The generated PNG is an offline diagnostic report.  ``x_m/y_m/z_m`` in a
witd CSV are encoder-and-model-derived TCP coordinates, not an external TCP
measurement.  Use an external measuring device for a physical accuracy claim.
"""

from __future__ import annotations

import argparse
import csv
import math
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable


_ACTUAL_PATTERN = re.compile(r"^j(\d+)_actual_rad$")
_GRAVITY_POSITION_PATTERN = re.compile(r"^j(\d+)_q_rad$")


@dataclass(frozen=True)
class MotionLog:
    source: Path
    elapsed_s: "object"
    labels: tuple[str, ...]
    label_name: str
    values: dict[str, "object"]
    joint_ids: tuple[int, ...]


def _finite_or_nan(text: str | None, column: str, line: int) -> float:
    if text is None or not text.strip():
        return math.nan
    try:
        value = float(text)
    except ValueError as exc:
        raise ValueError(f"第{line}行的 {column} 不是有效数字") from exc
    if not math.isfinite(value):
        return math.nan
    return value


def _detected_joint_ids(fieldnames: Iterable[str]) -> tuple[int, ...]:
    actual_ids: set[int] = set()
    gravity_ids: set[int] = set()
    for name in fieldnames:
        actual_match = _ACTUAL_PATTERN.match(name)
        gravity_match = _GRAVITY_POSITION_PATTERN.match(name)
        if actual_match:
            actual_ids.add(int(actual_match.group(1)))
        if gravity_match:
            gravity_ids.add(int(gravity_match.group(1)))
    return tuple(sorted(actual_ids or gravity_ids))


def load_motion_log(path: Path, np: "object") -> MotionLog:
    """Load only the columns required by the report."""

    with path.open(newline="", encoding="utf-8-sig") as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames is None or "elapsed_s" not in reader.fieldnames:
            raise ValueError("CSV必须包含 elapsed_s 列")

        joint_ids = _detected_joint_ids(reader.fieldnames)
        if not joint_ids:
            raise ValueError(
                "没有找到关节位置列；需要 jN_actual_rad 或 jN_q_rad"
            )

        label_name = "phase" if "phase" in reader.fieldnames else "state"
        if label_name not in reader.fieldnames:
            label_name = ""

        selected = {"x_m", "y_m", "z_m", "j7_v_rad_s", "j7_tau_nm"}
        for joint in joint_ids:
            selected.update(
                {
                    f"j{joint}_target_rad",
                    f"j{joint}_command_rad",
                    f"j{joint}_actual_rad",
                    f"j{joint}_q_rad",
                }
            )
        available = selected.intersection(reader.fieldnames)
        columns: dict[str, list[float]] = {name: [] for name in available}
        elapsed: list[float] = []
        labels: list[str] = []

        for line, row in enumerate(reader, start=2):
            elapsed.append(_finite_or_nan(row.get("elapsed_s"), "elapsed_s", line))
            labels.append(row.get(label_name, "").strip() if label_name else "")
            for name in available:
                columns[name].append(_finite_or_nan(row.get(name), name, line))

    if not elapsed:
        raise ValueError("CSV没有数据行")
    elapsed_array = np.asarray(elapsed, dtype=float)
    if not np.all(np.isfinite(elapsed_array)):
        raise ValueError("elapsed_s 不能包含空值或非有限数")
    if np.any(np.diff(elapsed_array) < 0.0):
        raise ValueError("elapsed_s 必须单调递增")

    return MotionLog(
        source=path,
        elapsed_s=elapsed_array,
        labels=tuple(labels),
        label_name=label_name,
        values={name: np.asarray(data, dtype=float) for name, data in columns.items()},
        joint_ids=joint_ids,
    )


def _actual_column(log: MotionLog, joint: int) -> str:
    normal = f"j{joint}_actual_rad"
    return normal if normal in log.values else f"j{joint}_q_rad"


def _phase_boundaries(
    elapsed_s: "object", labels: tuple[str, ...]
) -> list[tuple[float, str]]:
    boundaries: list[tuple[float, str]] = []
    previous: str | None = None
    for index, label in enumerate(labels):
        if label and label != previous:
            boundaries.append((float(elapsed_s[index]), label))
            previous = label
    return boundaries


def _window(
    log: MotionLog,
    start_s: float | None,
    end_s: float | None,
    np: "object",
) -> "object":
    mask = np.ones(log.elapsed_s.shape, dtype=bool)
    if start_s is not None:
        mask &= log.elapsed_s >= start_s
    if end_s is not None:
        mask &= log.elapsed_s <= end_s
    indices = np.flatnonzero(mask)
    if indices.size == 0:
        raise ValueError("指定时间范围内没有样本")
    return indices


def _plot_indices(indices: "object", max_points: int, np: "object") -> "object":
    if indices.size <= max_points:
        return indices
    offsets = np.linspace(0, indices.size - 1, max_points, dtype=int)
    return indices[offsets]


def _finite_errors(reference: "object", actual: "object", np: "object") -> "object":
    valid = np.isfinite(reference) & np.isfinite(actual)
    return actual[valid] - reference[valid]


def _format_joint_summary(log: MotionLog, indices: "object", np: "object") -> list[str]:
    lines = ["关节误差统计（反馈 - 参考）:"]
    for joint in log.joint_ids:
        actual = log.values[_actual_column(log, joint)][indices]
        command_name = f"j{joint}_command_rad"
        target_name = f"j{joint}_target_rad"
        reference_names = tuple(
            name for name in (target_name, command_name) if name in log.values
        )
        if not reference_names:
            finite = actual[np.isfinite(actual)]
            if finite.size:
                lines.append(
                    f"  J{joint}: 仅反馈，范围="
                    f"[{np.degrees(np.min(finite)):+.3f},"
                    f" {np.degrees(np.max(finite)):+.3f}] deg"
                )
            continue
        metrics: list[str] = []
        for reference_name in reference_names:
            errors = _finite_errors(log.values[reference_name][indices], actual, np)
            if not errors.size:
                continue
            rms = math.sqrt(float(np.mean(errors * errors)))
            final = float(errors[-1])
            label = "target" if reference_name == target_name else "command"
            metrics.append(
                f"vs {label}: max={np.degrees(np.max(np.abs(errors))):.4f} deg, "
                f"RMS={np.degrees(rms):.4f} deg, "
                f"final={np.degrees(final):+.4f} deg"
            )
        if metrics:
            lines.append(f"  J{joint}: " + " | ".join(metrics))
    return lines


def _attach_interactive_tools(figure: "object", np: "object") -> None:
    """Add MATLAB-like zoom and data inspection without extra dependencies."""

    annotations: dict[object, object] = {}

    def plotted_lines(axis: "object") -> list[object]:
        candidates: list[object] = []
        maximum_samples = 0
        for line in axis.get_lines():
            label = str(line.get_label())
            size = len(line.get_xdata())
            if label.startswith("_") or size <= 2:
                continue
            maximum_samples = max(maximum_samples, size)
            candidates.append(line)
        # Exclude axhline/axvline helpers and phase markers. Real sampled
        # curves on one panel all have the longest common data length.
        return [
            line for line in candidates
            if len(line.get_xdata()) == maximum_samples
        ]

    def annotation_for(axis: "object") -> "object":
        if axis not in annotations:
            annotations[axis] = axis.annotate(
                "",
                xy=(0.0, 0.0),
                xytext=(12, 12),
                textcoords="offset points",
                bbox={"boxstyle": "round", "fc": "white", "alpha": 0.92},
                arrowprops={"arrowstyle": "->", "color": "#475569"},
                fontsize=8,
                zorder=20,
            )
            annotations[axis].set_visible(False)
        return annotations[axis]

    def on_motion(event: "object") -> None:
        axis = event.inaxes
        if axis is None or event.xdata is None:
            changed = False
            for annotation in annotations.values():
                if annotation.get_visible():
                    annotation.set_visible(False)
                    changed = True
            if changed:
                figure.canvas.draw_idle()
            return

        lines = plotted_lines(axis)
        if not lines:
            return
        x_values = np.asarray(lines[0].get_xdata(), dtype=float)
        if not x_values.size:
            return
        index = int(np.searchsorted(x_values, event.xdata))
        index = min(max(index, 0), x_values.size - 1)
        if index and abs(x_values[index - 1] - event.xdata) < abs(
            x_values[index] - event.xdata
        ):
            index -= 1

        unit = axis.get_ylabel().strip()
        values: list[str] = [f"t = {x_values[index]:.6f} s"]
        y_anchor = 0.0
        for line in lines:
            y_values = np.asarray(line.get_ydata(), dtype=float)
            if index >= y_values.size or not np.isfinite(y_values[index]):
                continue
            y_value = float(y_values[index])
            y_anchor = y_value
            suffix = f" {unit}" if unit else ""
            values.append(f"{line.get_label()}: {y_value:+.6f}{suffix}")

        annotation = annotation_for(axis)
        annotation.xy = (float(x_values[index]), y_anchor)
        annotation.set_text("\n".join(values))
        annotation.set_visible(True)
        for other_axis, other in annotations.items():
            if other_axis is not axis:
                other.set_visible(False)
        figure.canvas.draw_idle()

    def on_scroll(event: "object") -> None:
        axis = event.inaxes
        if axis is None or event.xdata is None or event.ydata is None:
            return
        scale = 0.8 if event.button == "up" else 1.25
        x_left, x_right = axis.get_xlim()
        y_bottom, y_top = axis.get_ylim()
        x_ratio = (event.xdata - x_left) / (x_right - x_left)
        y_ratio = (event.ydata - y_bottom) / (y_top - y_bottom)
        x_width = (x_right - x_left) * scale
        y_height = (y_top - y_bottom) * scale
        axis.set_xlim(
            event.xdata - x_width * x_ratio,
            event.xdata + x_width * (1.0 - x_ratio),
        )
        axis.set_ylim(
            event.ydata - y_height * y_ratio,
            event.ydata + y_height * (1.0 - y_ratio),
        )
        figure.canvas.draw_idle()

    figure.canvas.mpl_connect("motion_notify_event", on_motion)
    figure.canvas.mpl_connect("figure_leave_event", on_motion)
    figure.canvas.mpl_connect("scroll_event", on_scroll)


def create_report(
    log: MotionLog,
    output: Path,
    target_xyz_m: tuple[float, float, float] | None,
    joint_unit: str,
    start_s: float | None,
    end_s: float | None,
    max_points: int,
    dpi: int,
    show: bool,
    np: "object",
) -> list[str]:
    # Import plotting only after argument parsing, so --help works without it.
    try:
        import matplotlib
    except ModuleNotFoundError as exc:
        raise RuntimeError(
            "缺少 matplotlib；请在 wit-pinocchio 环境中运行，或安装 matplotlib"
        ) from exc
    if not show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    full_indices = _window(log, start_s, end_s, np)
    plot_indices = _plot_indices(full_indices, max_points, np)
    time = log.elapsed_s[plot_indices]
    to_joint_unit = np.degrees if joint_unit == "deg" else (lambda value: value)
    joint_label = "deg" if joint_unit == "deg" else "rad"

    j7_actual = log.values.get("j7_actual_rad")
    has_gripper = j7_actual is not None and np.any(np.isfinite(j7_actual[full_indices]))
    rows = 5 if has_gripper else 4
    figure, axes = plt.subplots(rows, 2, figsize=(16, 3.75 * rows), sharex=True)
    flat_axes = axes.ravel()
    arm_joints = log.joint_ids[:6]
    phase_boundaries = _phase_boundaries(log.elapsed_s, log.labels)
    time_min = float(log.elapsed_s[full_indices[0]])
    time_max = float(log.elapsed_s[full_indices[-1]])

    position_panels = list(enumerate(arm_joints))
    if has_gripper:
        position_panels.append((8, 7))
    for panel, joint in position_panels:
        axis = flat_axes[panel]
        target_name = f"j{joint}_target_rad"
        command_name = f"j{joint}_command_rad"
        actual_name = _actual_column(log, joint)
        if target_name in log.values:
            axis.plot(
                time,
                to_joint_unit(log.values[target_name][plot_indices]),
                color="#d97706",
                linestyle="--",
                linewidth=1.2,
                label="trajectory target",
            )
        if command_name in log.values:
            axis.plot(
                time,
                to_joint_unit(log.values[command_name][plot_indices]),
                color="#2563eb",
                linestyle=":",
                linewidth=1.3,
                label="compensated motor command",
            )
        axis.plot(
            time,
            to_joint_unit(log.values[actual_name][plot_indices]),
            color="#059669",
            linewidth=1.25,
            label="measured feedback",
        )
        axis.set_title("J7 gripper position" if joint == 7 else f"J{joint} position")
        axis.set_ylabel(joint_label)
        axis.grid(True, alpha=0.25)
        axis.legend(loc="best", fontsize=8)

    for panel in range(len(arm_joints), 6):
        flat_axes[panel].set_visible(False)

    if has_gripper:
        flat_axes[8].set_xlabel("time (s)")
        torque_axis = flat_axes[9]
        if "j7_tau_nm" in log.values:
            torque_axis.plot(time, log.values["j7_tau_nm"][plot_indices],
                             color="#b45309", linewidth=1.2, label="measured torque")
            torque_axis.legend(loc="upper left", fontsize=8)
        if "j7_v_rad_s" in log.values:
            speed_axis = torque_axis.twinx()
            speed_axis.plot(time, log.values["j7_v_rad_s"][plot_indices],
                            color="#2563eb", linewidth=1, label="measured velocity")
            speed_axis.set_ylabel("rad/s")
            speed_axis.legend(loc="upper right", fontsize=8)
        torque_axis.set(title="J7 gripper torque and velocity", ylabel="N·m", xlabel="time (s)")
        torque_axis.grid(True, alpha=0.25)

    error_axis = flat_axes[6]
    plotted_error = False
    colors = plt.get_cmap("tab10")
    for color_index, joint in enumerate(arm_joints):
        command_name = f"j{joint}_command_rad"
        target_name = f"j{joint}_target_rad"
        # The compensated motor command deliberately includes gravity/load
        # offsets and is therefore not the trajectory to be followed in model
        # coordinates. Plot feedback against the trajectory target whenever
        # it exists; otherwise fall back to the raw command for older logs.
        reference_name = target_name if target_name in log.values else command_name
        actual_name = _actual_column(log, joint)
        if reference_name not in log.values:
            continue
        error = (
            log.values[actual_name][plot_indices]
            - log.values[reference_name][plot_indices]
        )
        error_axis.plot(
            time,
            to_joint_unit(error),
            linewidth=1.0,
            color=colors(color_index % 10),
            label=f"J{joint}",
        )
        plotted_error = True
    error_axis.set_title("Joint trajectory error (feedback - target)")
    error_axis.set_ylabel(joint_label)
    error_axis.set_xlabel("time (s)")
    error_axis.axhline(0.0, color="black", linewidth=0.7)
    error_axis.grid(True, alpha=0.25)
    if plotted_error:
        error_axis.legend(ncol=4, fontsize=8, loc="best")
    elif len(log.joint_ids) > 6:
        # Gravity logs have no target/command. Use this panel for J7 feedback,
        # which is recorded for transport diagnostics but is not gravity controlled.
        for color_index, joint in enumerate(log.joint_ids[6:]):
            actual_name = _actual_column(log, joint)
            error_axis.plot(
                time,
                to_joint_unit(log.values[actual_name][plot_indices]),
                linewidth=1.0,
                color=colors(color_index % 10),
                label=f"J{joint}",
            )
        error_axis.set_title("Additional joint position feedback")
        error_axis.legend(fontsize=8, loc="best")
    else:
        error_axis.text(
            0.5,
            0.5,
            "No target/command columns in this CSV",
            transform=error_axis.transAxes,
            ha="center",
            va="center",
        )

    tcp_axis = flat_axes[7]
    tcp_available = all(name in log.values for name in ("x_m", "y_m", "z_m"))
    if tcp_available:
        for name, color, label in (
            ("x_m", "#dc2626", "X"),
            ("y_m", "#16a34a", "Y"),
            ("z_m", "#2563eb", "Z"),
        ):
            tcp_axis.plot(
                time,
                log.values[name][plot_indices] * 1000.0,
                color=color,
                linewidth=1.2,
                label=f"{label} feedback",
            )
        if target_xyz_m is not None:
            for value, color, label in zip(
                target_xyz_m,
                ("#dc2626", "#16a34a", "#2563eb"),
                ("X", "Y", "Z"),
            ):
                tcp_axis.axhline(
                    value * 1000.0,
                    color=color,
                    linestyle="--",
                    linewidth=0.9,
                    alpha=0.8,
                    label=f"{label} target",
                )
        tcp_axis.legend(ncol=2, fontsize=8, loc="best")
    else:
        tcp_axis.text(
            0.5,
            0.5,
            "No x_m/y_m/z_m columns in this CSV",
            transform=tcp_axis.transAxes,
            ha="center",
            va="center",
        )
    tcp_axis.set_title("TCP position from encoder feedback and robot model")
    tcp_axis.set_ylabel("mm")
    tcp_axis.set_xlabel("time (s)")
    tcp_axis.grid(True, alpha=0.25)

    for axis in flat_axes:
        if not axis.get_visible():
            continue
        for boundary_time, _ in phase_boundaries:
            if time_min <= boundary_time <= time_max:
                axis.axvline(
                    boundary_time,
                    color="#64748b",
                    linewidth=0.6,
                    alpha=0.25,
                )

    if arm_joints:
        label_axis = flat_axes[0]
        for boundary_time, label in phase_boundaries:
            if time_min <= boundary_time <= time_max:
                label_axis.annotate(
                    label,
                    xy=(boundary_time, 1.0),
                    xycoords=("data", "axes fraction"),
                    xytext=(3, -3),
                    textcoords="offset points",
                    rotation=90,
                    va="top",
                    fontsize=7,
                    color="#475569",
                )

    sample_count = int(full_indices.size)
    duration = time_max - time_min
    figure.suptitle(
        f"WIT motion log: {log.source.name}\n"
        f"samples={sample_count}, interval={time_min:.3f}..{time_max:.3f} s, "
        f"duration={duration:.3f} s",
        fontsize=14,
    )
    figure.tight_layout(rect=(0.0, 0.0, 1.0, 0.96))
    output.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(output, dpi=dpi, bbox_inches="tight")
    if show:
        _attach_interactive_tools(figure, np)
        print(
            "交互窗口：滚轮缩放；工具栏可框选缩放/平移/复位；"
            "鼠标悬停曲线可查看当前采样点数值。"
        )
        plt.show()
    plt.close(figure)

    summary = [
        f"CSV：{log.source}",
        f"样本：{sample_count}，时间范围：{time_min:.3f}～{time_max:.3f} s",
        f"图表：{output}",
    ]
    summary.extend(_format_joint_summary(log, full_indices, np))
    if tcp_available and target_xyz_m is not None:
        final_xyz = np.asarray(
            [
                log.values["x_m"][full_indices[-1]],
                log.values["y_m"][full_indices[-1]],
                log.values["z_m"][full_indices[-1]],
            ]
        )
        target_xyz = np.asarray(target_xyz_m)
        if np.all(np.isfinite(final_xyz)):
            error_mm = float(np.linalg.norm(final_xyz - target_xyz) * 1000.0)
            summary.append(
                "末端最终值（编码器+模型）："
                f"[{final_xyz[0]:.6f}, {final_xyz[1]:.6f}, {final_xyz[2]:.6f}] m"
            )
            summary.append(f"相对 --target-xyz 的最终误差：{error_mm:.4f} mm")
    return summary


def _positive_int(value: str) -> int:
    parsed = int(value)
    if parsed <= 0:
        raise argparse.ArgumentTypeError("必须大于0")
    return parsed


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path, help="witd生成的运动学或重力补偿CSV")
    parser.add_argument(
        "-o",
        "--output",
        type=Path,
        help="输出PNG；默认与CSV同目录，文件名增加_motion.png",
    )
    parser.add_argument(
        "--target-xyz",
        nargs=3,
        type=float,
        metavar=("X", "Y", "Z"),
        help="可选TCP目标，单位m；用于叠加目标线和计算最终模型误差",
    )
    parser.add_argument(
        "--joint-unit", choices=("deg", "rad"), default="deg", help="关节图单位"
    )
    parser.add_argument("--start-s", type=float, help="只分析该时刻之后的数据")
    parser.add_argument("--end-s", type=float, help="只分析该时刻之前的数据")
    parser.add_argument(
        "--max-points",
        type=_positive_int,
        default=20000,
        help="每条曲线最多绘制的点数；统计始终使用全部样本",
    )
    parser.add_argument("--dpi", type=_positive_int, default=160)
    parser.add_argument(
        "--show",
        action="store_true",
        help="打开交互窗口：滚轮缩放、工具栏平移/框选、悬停查看采样值",
    )
    args = parser.parse_args()

    csv_path = args.csv.expanduser().resolve()
    if not csv_path.is_file():
        parser.error(f"CSV不存在：{csv_path}")
    if args.start_s is not None and not math.isfinite(args.start_s):
        parser.error("--start-s必须是有限数")
    if args.end_s is not None and not math.isfinite(args.end_s):
        parser.error("--end-s必须是有限数")
    if (
        args.start_s is not None
        and args.end_s is not None
        and args.start_s > args.end_s
    ):
        parser.error("--start-s不能大于--end-s")
    if args.target_xyz is not None and not all(
        math.isfinite(value) for value in args.target_xyz
    ):
        parser.error("--target-xyz必须是有限数")

    try:
        import numpy as np
    except ModuleNotFoundError as exc:
        parser.error(f"缺少 numpy：{exc}")

    output = (
        args.output.expanduser().resolve()
        if args.output
        else csv_path.with_name(f"{csv_path.stem}_motion.png")
    )
    try:
        log = load_motion_log(csv_path, np)
        summary = create_report(
            log=log,
            output=output,
            target_xyz_m=tuple(args.target_xyz) if args.target_xyz else None,
            joint_unit=args.joint_unit,
            start_s=args.start_s,
            end_s=args.end_s,
            max_points=args.max_points,
            dpi=args.dpi,
            show=args.show,
            np=np,
        )
    except (OSError, RuntimeError, ValueError) as exc:
        parser.error(str(exc))

    print("\n".join(summary))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
