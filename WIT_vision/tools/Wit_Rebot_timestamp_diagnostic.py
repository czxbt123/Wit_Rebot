#!/usr/bin/env python3
"""Measure RGB-D timestamp domains, skew, host latency and clock drift."""

from __future__ import annotations

import argparse
import csv
from datetime import datetime
from pathlib import Path
import time

import numpy as np
import yaml


ROOT = Path(__file__).resolve().parents[2]
CAMERAS = {
    "d405": ROOT / "WIT_vision/camera/realsense_d405/config/camera.yaml",
    "gemini305": ROOT / "WIT_vision/camera/gemini305/config/camera.yaml",
}


def _settings(camera: str) -> dict:
    return yaml.safe_load(CAMERAS[camera].read_text(encoding="utf-8"))


def _gemini305_rows(settings: dict, duration_s: float, warmup: int) -> tuple[list[dict], dict]:
    from pyorbbecsdk import (
        Config,
        OBAlignMode,
        OBFormat,
        OBFrameAggregateOutputMode,
        OBSensorType,
        Pipeline,
    )

    formats = {
        "BGR": OBFormat.BGR,
        "MJPG": OBFormat.MJPG,
        "RGB": OBFormat.RGB,
        "UYVY": OBFormat.UYVY,
        "Y16": OBFormat.Y16,
        "YUYV": OBFormat.YUYV,
    }
    pipeline = Pipeline()
    config = Config()
    for name, sensor in (
        ("color", OBSensorType.COLOR_SENSOR),
        ("depth", OBSensorType.DEPTH_SENSOR),
    ):
        values = settings["streams"][name]
        profiles = pipeline.get_stream_profile_list(sensor)
        profile = profiles.get_video_stream_profile(
            int(values["width"]),
            int(values["height"]),
            formats[str(values["format"]).upper()],
            int(values["fps"]),
        )
        config.enable_stream(profile)
    alignment = str(settings.get("alignment", {}).get("mode", "software")).lower()
    config.set_align_mode(
        OBAlignMode.SW_MODE
        if alignment == "software"
        else OBAlignMode.HW_MODE
        if alignment == "hardware"
        else OBAlignMode.DISABLE
    )
    config.set_frame_aggregate_output_mode(OBFrameAggregateOutputMode.FULL_FRAME_REQUIRE)
    if bool(settings.get("alignment", {}).get("frame_sync", True)):
        pipeline.enable_frame_sync()
    pipeline.start(config)
    device = pipeline.get_device()
    global_supported = bool(device.is_global_timestamp_supported())
    if global_supported:
        device.enable_global_timestamp(True)
    rows: list[dict] = []
    try:
        received = 0
        started = time.monotonic()
        while time.monotonic() - started < duration_s or received < warmup:
            frames = pipeline.wait_for_frames(1500)
            host_mono_ns = time.monotonic_ns()
            host_real_ns = time.time_ns()
            if frames is None:
                continue
            color = frames.get_color_frame()
            depth = frames.get_depth_frame()
            if color is None or depth is None:
                continue
            received += 1
            if received <= warmup:
                started = time.monotonic()
                continue
            rows.append(
                {
                    "sample": len(rows) + 1,
                    "host_monotonic_ns": host_mono_ns,
                    "host_realtime_ns": host_real_ns,
                    "color_frame_number": int(color.get_index()),
                    "depth_frame_number": int(depth.get_index()),
                    "color_device_us": int(color.get_timestamp_us()),
                    "depth_device_us": int(depth.get_timestamp_us()),
                    "color_system_us": int(color.get_system_timestamp_us()),
                    "depth_system_us": int(depth.get_system_timestamp_us()),
                    "color_global_us": int(color.get_global_timestamp_us()),
                    "depth_global_us": int(depth.get_global_timestamp_us()),
                    "color_domain": "device_clock",
                    "depth_domain": "device_clock",
                }
            )
    finally:
        pipeline.stop()
    return rows, {"global_timestamp_supported": global_supported}


def _metadata_us(frame, value) -> int:
    try:
        if frame.supports_frame_metadata(value):
            # librealsense reports TIME_OF_ARRIVAL in milliseconds, while the
            # rest of this diagnostic stores timestamps in microseconds.
            return int(round(float(frame.get_frame_metadata(value)) * 1000.0))
    except RuntimeError:
        pass
    return 0


def _d405_rows(settings: dict, duration_s: float, warmup: int) -> tuple[list[dict], dict]:
    import pyrealsense2 as rs

    formats = {"BGR8": rs.format.bgr8, "RGB8": rs.format.rgb8, "Z16": rs.format.z16}
    pipeline = rs.pipeline()
    config = rs.config()
    serial = str(settings.get("device", {}).get("serial", "")).strip()
    if serial:
        config.enable_device(serial)
    for name, stream in (("color", rs.stream.color), ("depth", rs.stream.depth)):
        values = settings["streams"][name]
        config.enable_stream(
            stream,
            int(values["width"]),
            int(values["height"]),
            formats[str(values["format"]).upper()],
            int(values["fps"]),
        )
    profile = pipeline.start(config)
    global_enabled = []
    for sensor in profile.get_device().query_sensors():
        if sensor.supports(rs.option.global_time_enabled):
            sensor.set_option(rs.option.global_time_enabled, 1.0)
            global_enabled.append(str(sensor.get_info(rs.camera_info.name)))
    rows: list[dict] = []
    try:
        for _ in range(warmup):
            pipeline.wait_for_frames(1500)
        started = time.monotonic()
        while time.monotonic() - started < duration_s:
            frames = pipeline.wait_for_frames(1500)
            host_mono_ns = time.monotonic_ns()
            host_real_ns = time.time_ns()
            color = frames.get_color_frame()
            depth = frames.get_depth_frame()
            if not color or not depth:
                continue
            color_domain = str(color.get_frame_timestamp_domain()).split(".")[-1]
            depth_domain = str(depth.get_frame_timestamp_domain()).split(".")[-1]
            color_us = int(round(float(color.get_timestamp()) * 1000.0))
            depth_us = int(round(float(depth.get_timestamp()) * 1000.0))
            color_global = color_us if color_domain in {"global_time", "system_time"} else 0
            depth_global = depth_us if depth_domain in {"global_time", "system_time"} else 0
            rows.append(
                {
                    "sample": len(rows) + 1,
                    "host_monotonic_ns": host_mono_ns,
                    "host_realtime_ns": host_real_ns,
                    "color_frame_number": int(color.get_frame_number()),
                    "depth_frame_number": int(depth.get_frame_number()),
                    "color_device_us": color_us,
                    "depth_device_us": depth_us,
                    "color_system_us": _metadata_us(color, rs.frame_metadata_value.time_of_arrival),
                    "depth_system_us": _metadata_us(depth, rs.frame_metadata_value.time_of_arrival),
                    "color_global_us": color_global,
                    "depth_global_us": depth_global,
                    "color_domain": color_domain,
                    "depth_domain": depth_domain,
                }
            )
    finally:
        pipeline.stop()
    return rows, {"global_time_enabled_sensors": global_enabled}


def _percentile(values: np.ndarray, percentile: float) -> float:
    return float(np.percentile(values, percentile)) if values.size else float("nan")


def _summary(rows: list[dict], elapsed_s: float, extra: dict) -> list[str]:
    if not rows:
        raise RuntimeError("no complete RGB-D frames were received")
    device_delta = np.asarray(
        [abs(row["color_device_us"] - row["depth_device_us"]) for row in rows],
        dtype=np.float64,
    )
    color_device = np.asarray([row["color_device_us"] for row in rows], dtype=np.float64)
    host_mono = np.asarray([row["host_monotonic_ns"] / 1000.0 for row in rows])
    color_global = np.asarray([row["color_global_us"] for row in rows], dtype=np.float64)
    color_system = np.asarray([row["color_system_us"] for row in rows], dtype=np.float64)
    lines = [
        f"complete_frames: {len(rows)} ({len(rows) / max(elapsed_s, 1e-9):.2f} fps)",
        "color_domains: " + ", ".join(sorted({row["color_domain"] for row in rows})),
        "depth_domains: " + ", ".join(sorted({row["depth_domain"] for row in rows})),
        (
            "rgb_depth_device_skew_us p50/p95/max: "
            f"{_percentile(device_delta, 50):.1f} / "
            f"{_percentile(device_delta, 95):.1f} / {device_delta.max():.1f}"
        ),
    ]
    if len(rows) >= 10 and np.ptp(color_device) > 0:
        x = color_device - color_device[0]
        y = host_mono - host_mono[0]
        slope, intercept = np.polyfit(x, y, 1)
        residual = y - (slope * x + intercept)
        lines.append(f"device_to_host_fitted_drift_ppm: {(slope - 1.0) * 1e6:.2f}")
        lines.append(
            "device_to_host_fit_residual_us p50/p95/max: "
            f"{_percentile(np.abs(residual), 50):.1f} / "
            f"{_percentile(np.abs(residual), 95):.1f} / {np.max(np.abs(residual)):.1f}"
        )
    valid_global = color_global > 0
    lines.append(f"valid_global_timestamps: {int(valid_global.sum())}/{len(rows)}")
    if np.any(valid_global):
        host_real = np.asarray([row["host_realtime_ns"] / 1000.0 for row in rows])
        latency = host_real[valid_global] - color_global[valid_global]
        lines.append(
            "host_receive_minus_global_us p50/p95/max: "
            f"{_percentile(latency, 50):.1f} / {_percentile(latency, 95):.1f} / "
            f"{latency.max():.1f}"
        )
        if int(valid_global.sum()) >= 10 and np.ptp(color_global[valid_global]) > 0:
            x = color_global[valid_global] - color_global[valid_global][0]
            y = host_real[valid_global] - host_real[valid_global][0]
            slope, intercept = np.polyfit(x, y, 1)
            residual = y - (slope * x + intercept)
            lines.append(
                f"global_to_host_fitted_drift_ppm: {(slope - 1.0) * 1e6:.2f}"
            )
            lines.append(
                "global_to_host_fit_residual_us p50/p95/max: "
                f"{_percentile(np.abs(residual), 50):.1f} / "
                f"{_percentile(np.abs(residual), 95):.1f} / "
                f"{np.max(np.abs(residual)):.1f}"
            )
    both = (color_global > 0) & (color_system > 0)
    if np.any(both):
        transport = color_system[both] - color_global[both]
        lines.append(
            "camera_system_minus_global_us p50/p95/max: "
            f"{_percentile(transport, 50):.1f} / {_percentile(transport, 95):.1f} / "
            f"{transport.max():.1f}"
        )
    lines.extend(f"{key}: {value}" for key, value in extra.items())
    return lines


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera", choices=tuple(CAMERAS), required=True)
    parser.add_argument("--duration-s", type=float, default=30.0)
    parser.add_argument("--warmup-frames", type=int, default=30)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.duration_s <= 0 or args.warmup_frames < 0:
        parser.error("duration must be positive and warmup must be non-negative")
    output = (
        args.output.expanduser().resolve()
        if args.output
        else ROOT
        / "logs/timing"
        / f"{args.camera}_{datetime.now().astimezone().strftime('%Y%m%d_%H%M%S')}.csv"
    )
    output.parent.mkdir(parents=True, exist_ok=True)
    settings = _settings(args.camera)
    started = time.monotonic()
    if args.camera == "gemini305":
        rows, extra = _gemini305_rows(settings, args.duration_s, args.warmup_frames)
    else:
        rows, extra = _d405_rows(settings, args.duration_s, args.warmup_frames)
    elapsed = time.monotonic() - started
    fields = list(rows[0])
    with output.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    print(f"camera: {args.camera}")
    print(f"csv: {output}")
    for line in _summary(rows, args.duration_s, extra):
        print(line)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
