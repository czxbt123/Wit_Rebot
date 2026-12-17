#!/usr/bin/env python3
"""Export per-device RGB-D calibration and usable color intrinsics."""

import os
from pathlib import Path

import yaml

from wit_vision.camera import open_camera
from wit_vision.calibration.config_io import write_factory_rgbd


ROOT = Path(os.environ.get("WIT_CAMERA_ROOT", Path(__file__).resolve().parents[1]))


def main() -> int:
    with open_camera(ROOT / "config" / "camera.yaml") as camera:
        for _ in range(5):
            camera.read()
        calibration = camera.calibration()
        backend = str(camera.settings.get("backend", "unknown"))
        serial = camera.serial_number
        color_fps = int(camera.settings["streams"]["color"]["fps"])
    output = ROOT / "calibration" / "factory_rgbd.yaml"
    write_factory_rgbd(output, calibration)
    document = yaml.safe_load(output.read_text(encoding="utf-8"))
    document["device"] = {"backend": backend, "serial": serial}
    output.write_text(yaml.safe_dump(document, sort_keys=False), encoding="utf-8")
    print(f"Saved: {output}")
    if calibration.color is None:
        print(
            "SDK color intrinsics are invalid (all zeros). "
            "Run Wit_Rebot_intrinsics_capture.py and Wit_Rebot_intrinsics_solve.py before hand-eye calibration."
        )
    else:
        color_output = ROOT / "calibration" / "intrinsics.yaml"
        color_document = {
            "schema_version": 1,
            "calibration_type": "color_intrinsics",
            "model": "opencv_pinhole",
            "source": "device_factory_calibration",
            "device": {
                "backend": backend,
                "serial": serial,
                "stream": (
                    f"{calibration.color.width}x{calibration.color.height}@"
                    f"{color_fps}"
                ),
            },
            "color": calibration.color.to_dict(),
            "metrics": {
                "source": "factory_eeprom_via_camera_sdk",
                "independently_revalidated": False,
            },
        }
        color_output.write_text(
            yaml.safe_dump(color_document, sort_keys=False), encoding="utf-8"
        )
        print(f"Saved: {color_output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
