"""Orbbec Gemini 305 backend using the official SDK v2 Python wrapper."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import cv2
import numpy as np
import yaml

from wit_vision.camera.base import (
    CameraBackend,
    CameraIntrinsics,
    FrameBundle,
    RgbdCalibration,
)
from wit_vision.geometry.transforms import make_transform

from pyorbbecsdk import (
    Config,
    OBAlignMode,
    OBError,
    OBFormat,
    OBFrameAggregateOutputMode,
    OBPropertyID,
    OBSensorType,
    Pipeline,
)


_FORMATS = {
    "BGR": OBFormat.BGR,
    "MJPG": OBFormat.MJPG,
    "RGB": OBFormat.RGB,
    "UYVY": OBFormat.UYVY,
    "Y16": OBFormat.Y16,
    "YUYV": OBFormat.YUYV,
}


def _color_to_bgr(frame: Any) -> np.ndarray | None:
    width = int(frame.get_width())
    height = int(frame.get_height())
    fmt = frame.get_format()
    data = np.asanyarray(frame.get_data())
    if fmt == OBFormat.BGR:
        return data.reshape(height, width, 3).copy()
    if fmt == OBFormat.RGB:
        return cv2.cvtColor(data.reshape(height, width, 3), cv2.COLOR_RGB2BGR)
    if fmt == OBFormat.MJPG:
        return cv2.imdecode(data.reshape(-1), cv2.IMREAD_COLOR)
    if fmt == OBFormat.YUYV:
        return cv2.cvtColor(data.reshape(height, width, 2), cv2.COLOR_YUV2BGR_YUY2)
    if fmt == OBFormat.UYVY:
        return cv2.cvtColor(data.reshape(height, width, 2), cv2.COLOR_YUV2BGR_UYVY)
    return None


class OrbbecGemini305Camera(CameraBackend):
    """Return synchronized color and depth aligned to the color frame."""

    def __init__(self, config_path: str | Path) -> None:
        self.config_path = Path(config_path)
        self.settings = yaml.safe_load(
            self.config_path.read_text(encoding="utf-8")
        )
        self.pipeline: Pipeline | None = None
        self._serial_number: str | None = None
        self._aligned_to_color = False
        self._started = False

    @staticmethod
    def _profile(pipeline: Pipeline, sensor: Any, values: dict[str, Any]) -> Any:
        fmt_name = str(values["format"]).upper()
        if fmt_name not in _FORMATS:
            raise ValueError(f"unsupported Gemini 305 format: {fmt_name}")
        profiles = pipeline.get_stream_profile_list(sensor)
        return profiles.get_video_stream_profile(
            int(values["width"]),
            int(values["height"]),
            _FORMATS[fmt_name],
            int(values["fps"]),
        )

    def _apply_color_controls(self, pipeline: Pipeline) -> None:
        values = self.settings.get("color_controls") or {}
        if not values:
            return
        device = pipeline.get_device()
        try:
            if "power_line_frequency" in values:
                device.set_int_property(
                    OBPropertyID.OB_PROP_COLOR_POWER_LINE_FREQUENCY_INT,
                    int(values["power_line_frequency"]),
                )
            if "auto_exposure" in values:
                device.set_bool_property(
                    OBPropertyID.OB_PROP_COLOR_AUTO_EXPOSURE_BOOL,
                    bool(values["auto_exposure"]),
                )
            if "auto_white_balance" in values:
                device.set_bool_property(
                    OBPropertyID.OB_PROP_COLOR_AUTO_WHITE_BALANCE_BOOL,
                    bool(values["auto_white_balance"]),
                )
        except OBError as error:
            raise RuntimeError(f"failed to configure Gemini 305 RGB: {error}") from error

    def start(self) -> None:
        if self._started:
            return
        pipeline = Pipeline()
        config = Config()
        streams = self.settings["streams"]
        if bool(streams["color"].get("enabled", True)):
            config.enable_stream(
                self._profile(pipeline, OBSensorType.COLOR_SENSOR, streams["color"])
            )
        if bool(streams["depth"].get("enabled", True)):
            config.enable_stream(
                self._profile(pipeline, OBSensorType.DEPTH_SENSOR, streams["depth"])
            )

        align_mode = str((self.settings.get("alignment") or {}).get("mode", "software")).lower()
        if align_mode == "software":
            config.set_align_mode(OBAlignMode.SW_MODE)
            self._aligned_to_color = True
        elif align_mode == "hardware":
            config.set_align_mode(OBAlignMode.HW_MODE)
            self._aligned_to_color = True
        else:
            config.set_align_mode(OBAlignMode.DISABLE)
            self._aligned_to_color = False
        config.set_frame_aggregate_output_mode(
            OBFrameAggregateOutputMode.FULL_FRAME_REQUIRE
        )
        if bool((self.settings.get("alignment") or {}).get("frame_sync", True)):
            pipeline.enable_frame_sync()
        try:
            pipeline.start(config)
            self._apply_color_controls(pipeline)
        except Exception:
            try:
                pipeline.stop()
            except Exception:
                pass
            raise

        info = pipeline.get_device().get_device_info()
        self._serial_number = str(info.get_serial_number())
        expected = str((self.settings.get("device") or {}).get("serial", "")).strip()
        if expected and self._serial_number != expected:
            pipeline.stop()
            raise RuntimeError(
                f"Gemini 305 serial {self._serial_number} != configured {expected}"
            )
        self.pipeline = pipeline
        self._started = True

    def read(self, timeout_ms: int | None = None) -> FrameBundle | None:
        if not self._started or self.pipeline is None:
            raise RuntimeError("Camera is not started")
        timeout = int(
            timeout_ms
            if timeout_ms is not None
            else self.settings.get("capture", {}).get("timeout_ms", 1500)
        )
        frames = self.pipeline.wait_for_frames(timeout)
        if frames is None:
            return None
        color_frame = frames.get_color_frame()
        depth_frame = frames.get_depth_frame()
        color = _color_to_bgr(color_frame) if color_frame is not None else None
        depth = None
        if depth_frame is not None:
            raw = np.frombuffer(depth_frame.get_data(), dtype=np.uint16).reshape(
                depth_frame.get_height(), depth_frame.get_width()
            )
            depth = raw.astype(np.float32) * float(depth_frame.get_depth_scale())
            minimum = int(
                self.settings.get("capture", {}).get("min_valid_depth_pixels", 1)
            )
            if int(np.count_nonzero(depth)) < minimum:
                depth = None
        return FrameBundle(
            color_bgr=color,
            depth_mm=depth,
            color_timestamp_ms=(
                float(color_frame.get_timestamp()) if color_frame is not None else None
            ),
            depth_timestamp_ms=(
                float(depth_frame.get_timestamp()) if depth_frame is not None else None
            ),
        )

    @staticmethod
    def _intrinsics(value: Any, distortion: Any) -> CameraIntrinsics:
        return CameraIntrinsics(
            width=int(value.width),
            height=int(value.height),
            fx=float(value.fx),
            fy=float(value.fy),
            cx=float(value.cx),
            cy=float(value.cy),
            distortion=tuple(
                float(item)
                for item in (
                    distortion.k1,
                    distortion.k2,
                    distortion.p1,
                    distortion.p2,
                    distortion.k3,
                    distortion.k4,
                    distortion.k5,
                    distortion.k6,
                )
            ),
        )

    def calibration(self) -> RgbdCalibration:
        if not self._started or self.pipeline is None:
            raise RuntimeError("Camera is not started")
        values = self.pipeline.get_camera_param()
        color = self._intrinsics(values.rgb_intrinsic, values.rgb_distortion)
        if self._aligned_to_color:
            return RgbdCalibration(color, color, np.eye(4, dtype=np.float64))
        depth = self._intrinsics(values.depth_intrinsic, values.depth_distortion)
        rotation = np.asarray(values.transform.rot, dtype=np.float64).reshape(3, 3)
        translation_m = (
            np.asarray(values.transform.transform, dtype=np.float64).reshape(3)
            / 1000.0
        )
        return RgbdCalibration(color, depth, make_transform(rotation, translation_m))

    @property
    def serial_number(self) -> str | None:
        return self._serial_number

    def stop(self) -> None:
        if self._started and self.pipeline is not None:
            self.pipeline.stop()
        self.pipeline = None
        self._serial_number = None
        self._started = False

