"""Intel RealSense D405 backend using the official pyrealsense2 wrapper."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import numpy as np
import pyrealsense2 as rs
import yaml

from wit_vision.camera.base import (
    CameraBackend,
    CameraIntrinsics,
    FrameBundle,
    RgbdCalibration,
)
from wit_vision.geometry.transforms import make_transform


_FORMATS = {
    "BGR8": rs.format.bgr8,
    "RGB8": rs.format.rgb8,
    "Z16": rs.format.z16,
}


def _intrinsics(profile: Any) -> CameraIntrinsics:
    value = profile.as_video_stream_profile().get_intrinsics()
    return CameraIntrinsics(
        width=int(value.width),
        height=int(value.height),
        fx=float(value.fx),
        fy=float(value.fy),
        cx=float(value.ppx),
        cy=float(value.ppy),
        distortion=tuple(float(item) for item in value.coeffs),
    )


class RealSenseD405Camera(CameraBackend):
    """Own one D405 pipeline and return depth registered to the color image."""

    def __init__(self, config_path: str | Path) -> None:
        self.config_path = Path(config_path)
        self.settings = yaml.safe_load(
            self.config_path.read_text(encoding="utf-8")
        )
        self.pipeline: rs.pipeline | None = None
        self.profile: rs.pipeline_profile | None = None
        self._align: rs.align | None = None
        self._depth_scale_m = 0.001
        self._serial_number: str | None = None
        self._started = False

    @staticmethod
    def _format(name: str) -> Any:
        try:
            return _FORMATS[name.upper()]
        except KeyError as error:
            raise ValueError(f"unsupported RealSense format: {name}") from error

    def _apply_controls(self, device: Any) -> None:
        controls = self.settings.get("color_controls") or {}
        if not controls:
            return
        sensors = list(device.query_sensors())
        if not sensors:
            raise RuntimeError("D405 did not expose a controllable sensor")
        sensor = sensors[0]

        def set_if_supported(option: Any, value: float) -> None:
            if sensor.supports(option):
                sensor.set_option(option, float(value))

        if "power_line_frequency" in controls:
            set_if_supported(
                rs.option.power_line_frequency,
                int(controls["power_line_frequency"]),
            )
        auto_exposure = bool(controls.get("auto_exposure", True))
        set_if_supported(rs.option.enable_auto_exposure, int(auto_exposure))
        if not auto_exposure:
            if "exposure_us" in controls:
                set_if_supported(rs.option.exposure, int(controls["exposure_us"]))
            if "gain" in controls:
                set_if_supported(rs.option.gain, int(controls["gain"]))
        auto_white_balance = bool(controls.get("auto_white_balance", True))
        set_if_supported(
            rs.option.enable_auto_white_balance, int(auto_white_balance)
        )
        if not auto_white_balance and "white_balance_k" in controls:
            set_if_supported(
                rs.option.white_balance, int(controls["white_balance_k"])
            )

    def start(self) -> None:
        if self._started:
            return
        pipeline = rs.pipeline()
        config = rs.config()
        expected_serial = str(
            (self.settings.get("device") or {}).get("serial", "")
        ).strip()
        if expected_serial:
            config.enable_device(expected_serial)
        for stream_name, stream_type in (
            ("color", rs.stream.color),
            ("depth", rs.stream.depth),
        ):
            values = self.settings["streams"][stream_name]
            if not bool(values.get("enabled", True)):
                continue
            config.enable_stream(
                stream_type,
                int(values["width"]),
                int(values["height"]),
                self._format(str(values["format"])),
                int(values["fps"]),
            )
        try:
            profile = pipeline.start(config)
        except RuntimeError as error:
            raise RuntimeError(
                "无法启动 RealSense D405；请确认 USB 3 连接、相机未被其他程序占用，"
                f"并检查配置 {self.config_path}: {error}"
            ) from error
        device = profile.get_device()
        self._serial_number = str(device.get_info(rs.camera_info.serial_number))
        if expected_serial and self._serial_number != expected_serial:
            pipeline.stop()
            raise RuntimeError(
                f"D405 serial {self._serial_number} != configured {expected_serial}"
            )
        depth_sensor = device.first_depth_sensor()
        self._depth_scale_m = float(depth_sensor.get_depth_scale())
        self._apply_controls(device)
        alignment = str(
            (self.settings.get("alignment") or {}).get("target", "color")
        ).lower()
        self._align = rs.align(rs.stream.color) if alignment == "color" else None
        self.pipeline = pipeline
        self.profile = profile
        self._started = True

    def read(self, timeout_ms: int | None = None) -> FrameBundle | None:
        if not self._started or self.pipeline is None:
            raise RuntimeError("Camera is not started")
        timeout = int(
            timeout_ms
            if timeout_ms is not None
            else self.settings.get("capture", {}).get("timeout_ms", 1000)
        )
        try:
            frames = self.pipeline.wait_for_frames(timeout)
        except RuntimeError as error:
            if "Frame didn't arrive" in str(error):
                return None
            raise
        if self._align is not None:
            frames = self._align.process(frames)
        color_frame = frames.get_color_frame()
        depth_frame = frames.get_depth_frame()
        if not color_frame and not depth_frame:
            return None
        color = (
            np.asanyarray(color_frame.get_data()).copy()
            if color_frame
            else None
        )
        if color is not None and str(color_frame.profile.format()) == "format.rgb8":
            color = color[..., ::-1].copy()
        depth = None
        if depth_frame:
            raw = np.asanyarray(depth_frame.get_data())
            depth = raw.astype(np.float32) * self._depth_scale_m * 1000.0
            minimum_valid = int(
                self.settings.get("capture", {}).get(
                    "min_valid_depth_pixels", 1
                )
            )
            if int(np.count_nonzero(depth)) < minimum_valid:
                depth = None
        return FrameBundle(
            color_bgr=color,
            depth_mm=depth,
            color_timestamp_ms=(
                float(color_frame.get_timestamp()) if color_frame else None
            ),
            depth_timestamp_ms=(
                float(depth_frame.get_timestamp()) if depth_frame else None
            ),
        )

    def calibration(self) -> RgbdCalibration:
        if not self._started or self.profile is None:
            raise RuntimeError("Camera is not started")
        color_profile = self.profile.get_stream(rs.stream.color)
        color = _intrinsics(color_profile)
        if self._align is not None:
            # read() returns depth resampled into the color optical frame.
            return RgbdCalibration(color, color, np.eye(4, dtype=np.float64))
        depth_profile = self.profile.get_stream(rs.stream.depth)
        depth = _intrinsics(depth_profile)
        extrinsics = depth_profile.get_extrinsics_to(color_profile)
        rotation = np.asarray(extrinsics.rotation, dtype=np.float64).reshape(3, 3)
        translation = np.asarray(extrinsics.translation, dtype=np.float64)
        return RgbdCalibration(
            color,
            depth,
            make_transform(rotation, translation),
        )

    @property
    def serial_number(self) -> str | None:
        return self._serial_number

    def stop(self) -> None:
        if self._started and self.pipeline is not None:
            self.pipeline.stop()
        self.pipeline = None
        self.profile = None
        self._align = None
        self._started = False

    def __enter__(self) -> "RealSenseD405Camera":
        self.start()
        return self

    def __exit__(self, *_: object) -> None:
        self.stop()
