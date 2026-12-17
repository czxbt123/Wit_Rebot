#!/usr/bin/env python3
"""Print the physical camera identity reported by the selected SDK backend."""

from __future__ import annotations

import json
import os
from pathlib import Path

from wit_vision.camera import open_camera


def main() -> int:
    root_value = os.environ.get("WIT_CAMERA_ROOT", "").strip()
    if not root_value:
        raise RuntimeError("WIT_CAMERA_ROOT is not set by the camera wrapper")
    root = Path(root_value).expanduser().resolve()
    with open_camera(root / "config/camera.yaml") as camera:
        identity = {
            "backend": str(camera.settings.get("backend") or ""),
            "serial": str(camera.serial_number or ""),
        }
    print("WIT_CAMERA_IDENTITY=" + json.dumps(identity, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
