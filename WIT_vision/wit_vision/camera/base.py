"""Stable contracts implemented by replaceable RGB-D camera backends."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class FrameBundle:
    """One host-side RGB-D observation.

    Depth values use millimetres. Timestamps use the camera SDK's millisecond
    clock and are intentionally kept separate because not every backend has
    hardware frame synchronization.
    """

    color_bgr: np.ndarray | None
    depth_mm: np.ndarray | None
    color_timestamp_ms: float | None
    depth_timestamp_ms: float | None


@dataclass(frozen=True)
class CameraIntrinsics:
    """Pinhole intrinsics plus OpenCV-ordered distortion coefficients."""

    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    distortion: tuple[float, ...] = ()

    def __post_init__(self) -> None:
        if self.width <= 0 or self.height <= 0:
            raise ValueError("intrinsic image size must be positive")
        if self.fx <= 0 or self.fy <= 0:
            raise ValueError("intrinsic focal lengths must be positive")
        values = (self.fx, self.fy, self.cx, self.cy, *self.distortion)
        if not np.all(np.isfinite(values)):
            raise ValueError("intrinsics must contain finite values")

    @property
    def matrix(self) -> np.ndarray:
        return np.array(
            [[self.fx, 0.0, self.cx], [0.0, self.fy, self.cy], [0.0, 0.0, 1.0]],
            dtype=np.float64,
        )

    @property
    def distortion_array(self) -> np.ndarray:
        return np.asarray(self.distortion, dtype=np.float64).reshape(-1, 1)

    def to_dict(self) -> dict:
        return {
            "width": self.width,
            "height": self.height,
            "fx": self.fx,
            "fy": self.fy,
            "cx": self.cx,
            "cy": self.cy,
            "distortion_opencv": list(self.distortion),
        }

    @classmethod
    def from_dict(cls, values: dict) -> "CameraIntrinsics":
        distortion = values.get("distortion_opencv", values.get("distortion", []))
        return cls(
            width=int(values["width"]),
            height=int(values["height"]),
            fx=float(values["fx"]),
            fy=float(values["fy"]),
            cx=float(values["cx"]),
            cy=float(values["cy"]),
            distortion=tuple(float(value) for value in distortion),
        )


@dataclass(frozen=True)
class RgbdCalibration:
    """Intrinsic models and depth-to-color rigid transform.

    ``depth_to_color`` maps homogeneous points expressed in the depth optical
    frame into the color optical frame and uses metres for translation.
    """

    color: CameraIntrinsics | None
    depth: CameraIntrinsics
    depth_to_color: np.ndarray

    def __post_init__(self) -> None:
        transform = np.asarray(self.depth_to_color, dtype=np.float64)
        if transform.shape != (4, 4) or not np.all(np.isfinite(transform)):
            raise ValueError("depth_to_color must be a finite 4x4 matrix")


class CameraBackend(ABC):
    """Minimal lifecycle shared by every WIT RGB-D camera backend."""

    @abstractmethod
    def start(self) -> None:
        """Open the device and start configured streams."""

    @abstractmethod
    def read(self, timeout_ms: int | None = None) -> FrameBundle | None:
        """Return one observation, or ``None`` on timeout."""

    @abstractmethod
    def calibration(self) -> RgbdCalibration:
        """Return calibration for the active stream profiles."""

    @abstractmethod
    def stop(self) -> None:
        """Stop streams and release the device."""

    @property
    def serial_number(self) -> str | None:
        """Return the opened device serial when the backend exposes one."""

        return None

    def __enter__(self) -> "CameraBackend":
        self.start()
        return self

    def __exit__(self, *_: object) -> None:
        self.stop()
