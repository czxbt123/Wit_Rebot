"""Human-readable calibration files with explicit frames and units."""

from __future__ import annotations

from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import yaml

from ..camera import CameraIntrinsics, RgbdCalibration
from ..geometry.transforms import validate_transform


def write_intrinsics(
    path: str | Path,
    intrinsics: CameraIntrinsics,
    metrics: dict,
    board: dict,
) -> None:
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    data = {
        "schema_version": 1,
        "calibration_type": "color_intrinsics",
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "model": "opencv_pinhole",
        "color": intrinsics.to_dict(),
        "metrics": metrics,
        "board": board,
    }
    target.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")


def load_intrinsics(path: str | Path) -> CameraIntrinsics:
    data = yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}
    color = data.get("color")
    if not isinstance(color, dict):
        raise ValueError("intrinsics YAML has no color mapping")
    return CameraIntrinsics.from_dict(color)


def write_factory_rgbd(path: str | Path, calibration: RgbdCalibration) -> None:
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    data = {
        "schema_version": 1,
        "calibration_type": "factory_rgbd",
        "translation_unit": "metre",
        "color": None if calibration.color is None else calibration.color.to_dict(),
        "depth": calibration.depth.to_dict(),
        "depth_to_color": calibration.depth_to_color.tolist(),
    }
    target.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")


def load_rgbd(
    factory_path: str | Path,
    color_intrinsics_path: str | Path | None = None,
) -> RgbdCalibration:
    data = yaml.safe_load(Path(factory_path).read_text(encoding="utf-8")) or {}
    color_data = data.get("color")
    color = CameraIntrinsics.from_dict(color_data) if isinstance(color_data, dict) else None
    if color_intrinsics_path is not None:
        color = load_intrinsics(color_intrinsics_path)
    depth_data = data.get("depth")
    if not isinstance(depth_data, dict):
        raise ValueError("factory RGB-D YAML has no depth mapping")
    return RgbdCalibration(
        color=color,
        depth=CameraIntrinsics.from_dict(depth_data),
        depth_to_color=validate_transform(np.asarray(data["depth_to_color"], dtype=float)),
    )
