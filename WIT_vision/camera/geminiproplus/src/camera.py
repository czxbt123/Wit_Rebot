"""Camera adapter for the legacy Orbbec Gemini Pro Plus/OpenNI device."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import cv2
import numpy as np
import yaml

from wit_vision.camera import (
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
    OBPropertyID,
    OBSensorType,
    Pipeline,
)


_FORMAT_BY_NAME = {
    "BGR": OBFormat.BGR,
    "I420": OBFormat.I420,
    "MJPG": OBFormat.MJPG,
    "NV12": OBFormat.NV12,
    "NV21": OBFormat.NV21,
    "RGB": OBFormat.RGB,
    "UYVY": OBFormat.UYVY,
    "Y10": OBFormat.Y10,
    "Y11": OBFormat.Y11,
    "Y12": OBFormat.Y12,
    "Y16": OBFormat.Y16,
    "YUYV": OBFormat.YUYV,
}


def _color_to_bgr(frame: Any) -> np.ndarray | None:
    width = frame.get_width()
    height = frame.get_height()
    fmt = frame.get_format()
    data = np.asanyarray(frame.get_data())

    if fmt == OBFormat.RGB:
        return cv2.cvtColor(data.reshape(height, width, 3), cv2.COLOR_RGB2BGR)
    if fmt == OBFormat.BGR:
        return data.reshape(height, width, 3).copy()
    if fmt == OBFormat.MJPG:
        return cv2.imdecode(data, cv2.IMREAD_COLOR)
    if fmt == OBFormat.YUYV:
        return cv2.cvtColor(data.reshape(height, width, 2), cv2.COLOR_YUV2BGR_YUY2)
    if fmt == OBFormat.UYVY:
        return cv2.cvtColor(data.reshape(height, width, 2), cv2.COLOR_YUV2BGR_UYVY)
    if fmt == OBFormat.I420:
        return cv2.cvtColor(data.reshape(height * 3 // 2, width), cv2.COLOR_YUV2BGR_I420)
    if fmt == OBFormat.NV12:
        return cv2.cvtColor(data.reshape(height * 3 // 2, width), cv2.COLOR_YUV2BGR_NV12)
    if fmt == OBFormat.NV21:
        return cv2.cvtColor(data.reshape(height * 3 // 2, width), cv2.COLOR_YUV2BGR_NV21)
    return None


class GeminiProPlusCamera(CameraBackend):
    """Own one SDK pipeline and expose synchronized RGB-D frames."""

    def __init__(self, config_path: str | Path) -> None:
        self.config_path = Path(config_path)
        self.settings = yaml.safe_load(self.config_path.read_text(encoding="utf-8"))
        self.pipeline: Pipeline | None = None
        self._started = False

    @staticmethod
    def _profile(pipeline: Pipeline, sensor: Any, settings: dict[str, Any]) -> Any:
        profiles = pipeline.get_stream_profile_list(sensor)
        fmt_name = str(settings.get("format", "ANY")).upper()
        fmt = _FORMAT_BY_NAME.get(fmt_name)
        if fmt is None:
            raise ValueError(f"Unsupported configured format: {fmt_name}")
        try:
            return profiles.get_video_stream_profile(
                int(settings["width"]),
                int(settings["height"]),
                fmt,
                int(settings["fps"]),
            )
        except OBError:
            profile = profiles.get_default_video_stream_profile()
            print(
                "Requested profile is unavailable; using default "
                f"{profile.get_width()}x{profile.get_height()}@{profile.get_fps()} "
                f"{profile.get_format()}"
            )
            return profile

    def start(self) -> None:
        if self._started:
            return

        pipeline = Pipeline()
        sdk_config = Config()
        streams = self.settings["streams"]

        if streams["color"]["enabled"]:
            sdk_config.enable_stream(
                self._profile(pipeline, OBSensorType.COLOR_SENSOR, streams["color"])
            )
        if streams["depth"]["enabled"]:
            sdk_config.enable_stream(
                self._profile(pipeline, OBSensorType.DEPTH_SENSOR, streams["depth"])
            )

        align_mode = str(self.settings["alignment"]["mode"]).lower()
        if align_mode == "hardware":
            sdk_config.set_align_mode(OBAlignMode.HW_MODE)
        elif align_mode == "software":
            sdk_config.set_align_mode(OBAlignMode.SW_MODE)
        else:
            sdk_config.set_align_mode(OBAlignMode.DISABLE)

        if self.settings["alignment"].get("frame_sync", True):
            try:
                pipeline.enable_frame_sync()
            except OBError as error:
                print(f"Frame sync is unavailable; continuing without it: {error}")

        pipeline.start(sdk_config)
        self._apply_depth_controls(pipeline)
        self._apply_color_controls(pipeline)
        self.pipeline = pipeline
        self._started = True

    def _apply_depth_controls(self, pipeline: Pipeline) -> None:
        """Apply the Gemini emitter/LDP state required for close-range depth."""
        controls = self.settings.get("depth_controls") or {}
        if not controls:
            return

        device = pipeline.get_device()
        try:
            if "laser_enabled" in controls:
                device.set_bool_property(
                    OBPropertyID.OB_PROP_LASER_BOOL,
                    bool(controls["laser_enabled"]),
                )
            if "ldp_enabled" in controls:
                device.set_bool_property(
                    OBPropertyID.OB_PROP_LDP_BOOL,
                    bool(controls["ldp_enabled"]),
                )
        except OBError as error:
            raise RuntimeError(
                f"failed to apply Gemini depth controls: {error}"
            ) from error

    def _apply_color_controls(self, pipeline: Pipeline) -> None:
        """Apply optional, reproducible RGB controls after the stream starts."""
        controls = self.settings.get("color_controls") or {}
        if not controls:
            return

        device = pipeline.get_device()
        try:
            if "power_line_frequency" in controls:
                device.set_int_property(
                    OBPropertyID.OB_PROP_COLOR_POWER_LINE_FREQUENCY_INT,
                    int(controls["power_line_frequency"]),
                )
            if "auto_exposure" in controls:
                device.set_bool_property(
                    OBPropertyID.OB_PROP_COLOR_AUTO_EXPOSURE_BOOL,
                    bool(controls["auto_exposure"]),
                )
            if not bool(controls.get("auto_exposure", True)):
                if "exposure" in controls:
                    device.set_int_property(
                        OBPropertyID.OB_PROP_COLOR_EXPOSURE_INT,
                        int(controls["exposure"]),
                    )
                if "gain" in controls:
                    device.set_int_property(
                        OBPropertyID.OB_PROP_COLOR_GAIN_INT,
                        int(controls["gain"]),
                    )
            if "auto_white_balance" in controls:
                device.set_bool_property(
                    OBPropertyID.OB_PROP_COLOR_AUTO_WHITE_BALANCE_BOOL,
                    bool(controls["auto_white_balance"]),
                )
            if not bool(controls.get("auto_white_balance", True)):
                if "white_balance" in controls:
                    device.set_int_property(
                        OBPropertyID.OB_PROP_COLOR_WHITE_BALANCE_INT,
                        int(controls["white_balance"]),
                    )
        except OBError as error:
            raise RuntimeError(f"failed to apply Gemini RGB controls: {error}") from error

    def read(self, timeout_ms: int | None = None) -> FrameBundle | None:
        if not self._started or self.pipeline is None:
            raise RuntimeError("Camera is not started")

        timeout = int(timeout_ms or self.settings["capture"]["timeout_ms"])
        frames = self.pipeline.wait_for_frames(timeout)
        if frames is None:
            return None

        color_frame = frames.get_color_frame()
        depth_frame = frames.get_depth_frame()
        color = _color_to_bgr(color_frame) if color_frame is not None else None
        depth = None
        if depth_frame is not None:
            depth = np.frombuffer(depth_frame.get_data(), dtype=np.uint16).reshape(
                depth_frame.get_height(), depth_frame.get_width()
            )
            depth = depth.astype(np.float32) * float(depth_frame.get_depth_scale())
            minimum_valid = int(
                self.settings.get("capture", {}).get(
                    "min_valid_depth_pixels", 1
                )
            )
            if minimum_valid < 1:
                raise ValueError("capture.min_valid_depth_pixels must be positive")
            if int(np.count_nonzero(depth)) < minimum_valid:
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

    def camera_parameters(self) -> Any:
        if not self._started or self.pipeline is None:
            raise RuntimeError("Camera is not started")
        return self.pipeline.get_camera_param()

    @property
    def serial_number(self) -> str | None:
        if not self._started or self.pipeline is None:
            return None
        return str(
            self.pipeline.get_device().get_device_info().get_serial_number()
        )

    @staticmethod
    def _intrinsics(value: Any, distortion: Any) -> CameraIntrinsics | None:
        if int(value.width) <= 0 or int(value.height) <= 0 or value.fx <= 0 or value.fy <= 0:
            return None
        # OpenCV's 8-term order is k1, k2, p1, p2, k3, k4, k5, k6.
        coefficients = (
            distortion.k1,
            distortion.k2,
            distortion.p1,
            distortion.p2,
            distortion.k3,
            distortion.k4,
            distortion.k5,
            distortion.k6,
        )
        return CameraIntrinsics(
            width=int(value.width),
            height=int(value.height),
            fx=float(value.fx),
            fy=float(value.fy),
            cx=float(value.cx),
            cy=float(value.cy),
            distortion=tuple(float(item) for item in coefficients),
        )

    def calibration(self) -> RgbdCalibration:
        parameters = self.camera_parameters()
        color = self._intrinsics(parameters.rgb_intrinsic, parameters.rgb_distortion)
        depth = self._intrinsics(
            parameters.depth_intrinsic, parameters.depth_distortion
        )
        if depth is None:
            raise RuntimeError("SDK did not provide valid depth intrinsics")
        rotation = np.asarray(parameters.transform.rot, dtype=np.float64).reshape(3, 3)
        # OBD2CTransform is depth-to-color and reports translation in mm.
        translation_m = (
            np.asarray(parameters.transform.transform, dtype=np.float64).reshape(3)
            / 1000.0
        )
        return RgbdCalibration(color, depth, make_transform(rotation, translation_m))

    def stop(self) -> None:
        if self._started and self.pipeline is not None:
            self.pipeline.stop()
        self.pipeline = None
        self._started = False

    def __enter__(self) -> "GeminiProPlusCamera":
        self.start()
        return self

    def __exit__(self, *_: Any) -> None:
        self.stop()

