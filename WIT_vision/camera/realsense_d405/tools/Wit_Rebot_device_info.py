#!/usr/bin/env python3
"""Enumerate the configured D405 and save reproducible metadata."""

from __future__ import annotations

import json
from pathlib import Path

import pyrealsense2 as rs


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "records" / "device_info.json"


def main() -> int:
    devices = list(rs.context().query_devices())
    if not devices:
        print("No RealSense device found")
        return 2
    records = []
    for device in devices:
        record = {
            "sdk_version": getattr(rs, "__version__", "unknown"),
            "name": device.get_info(rs.camera_info.name),
            "serial_number": device.get_info(rs.camera_info.serial_number),
            "firmware_version": device.get_info(rs.camera_info.firmware_version),
            "usb_type": device.get_info(rs.camera_info.usb_type_descriptor),
            "sensors": [],
        }
        for sensor in device.query_sensors():
            profiles = []
            for profile in sensor.get_stream_profiles():
                try:
                    video = profile.as_video_stream_profile()
                except RuntimeError:
                    continue
                profiles.append(
                    {
                        "stream": str(profile.stream_type()),
                        "format": str(profile.format()),
                        "width": video.width(),
                        "height": video.height(),
                        "fps": profile.fps(),
                    }
                )
            record["sensors"].append(
                {
                    "name": sensor.get_info(rs.camera_info.name),
                    "profiles": profiles,
                }
            )
        records.append(record)
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(
        json.dumps(records, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(records, indent=2, ensure_ascii=False))
    print(f"Saved: {OUTPUT}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
