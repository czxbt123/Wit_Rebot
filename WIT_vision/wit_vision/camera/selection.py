"""Choose one camera and its matching calibration for standalone vision tools."""

from __future__ import annotations

import os
from pathlib import Path
import sys


_VISION = Path(__file__).resolve().parents[2]


def selected_camera_paths(
    cfg: dict | None = None, *, base: Path = _VISION / "graspnet"
) -> tuple[Path, Path, Path]:
    """Return config, RGB-D calibration and color intrinsics without opening USB.

    Task launchers pin WIT_CAMERA_ROOT. A custom vision YAML may instead specify
    a camera config relative to its tool's root. Standard configs follow HT.
    """
    override = os.environ.get("WIT_CAMERA_ROOT", "").strip()
    camera = (cfg or {}).get("camera") or {}

    def resolve(value: str) -> Path:
        return (base / Path(value).expanduser()).resolve()

    if override:
        root = Path(override).expanduser().resolve()
        camera = {}
        config = root / "config/camera.yaml"
    elif camera.get("config"):
        config = resolve(camera["config"])
        root = config.parent.parent
    else:
        # Standalone tools also run with only WIT_vision on PYTHONPATH.
        if str(_VISION.parent) not in sys.path:
            sys.path.insert(0, str(_VISION.parent))
        from WIT_commissioning.common.camera_selection import selected_ht_camera

        selected = selected_ht_camera()
        root, config = selected.root, selected.config_path
    return (
        config,
        resolve(camera["factory_rgbd"]) if camera.get("factory_rgbd")
        else root / "calibration/factory_rgbd.yaml",
        resolve(camera["color_intrinsics"]) if camera.get("color_intrinsics")
        else root / "calibration/intrinsics.yaml",
    )
