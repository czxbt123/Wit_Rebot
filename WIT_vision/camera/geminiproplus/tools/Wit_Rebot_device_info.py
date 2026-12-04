#!/usr/bin/env python3
"""Enumerate the Gemini Pro Plus and persist reproducible device metadata."""

from __future__ import annotations

import json
from pathlib import Path

from pyorbbecsdk import Context, OBError, get_version


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "records" / "device_info.json"


def main() -> int:
    context = Context()
    devices = context.query_devices()
    if devices.get_count() == 0:
        print("No Orbbec device found")
        return 2

    try:
        device = devices.get_device_by_index(0)
    except OBError as error:
        print(f"Unable to open device: {error}")
        print(f"Install permissions with: sudo {ROOT / 'Wit_Rebot_install_udev.sh'}")
        return 3

    info = device.get_device_info()
    record = {
        "sdk_version": get_version(),
        "name": info.get_name(),
        "vid": f"0x{info.get_vid():04x}",
        "pid": f"0x{info.get_pid():04x}",
        "uid": info.get_uid(),
        "serial_number": info.get_serial_number(),
        "firmware_version": info.get_firmware_version(),
        "hardware_version": info.get_hardware_version(),
        "connection_type": info.get_connection_type(),
        "minimum_sdk_version": info.get_supported_min_sdk_version(),
        "sensors": [],
    }

    sensors = device.get_sensor_list()
    for index in range(sensors.get_count()):
        sensor = sensors.get_sensor_by_index(index)
        sensor_record = {"type": str(sensor.get_type()), "profiles": []}
        profiles = sensor.get_stream_profile_list()
        for profile_index in range(profiles.get_count()):
            profile = profiles.get_stream_profile_by_index(profile_index)
            item = {
                "type": str(profile.get_type()),
                "format": str(profile.get_format()),
            }
            if profile.is_video_stream_profile():
                video = profile.as_video_stream_profile()
                item.update(
                    width=video.get_width(),
                    height=video.get_height(),
                    fps=video.get_fps(),
                )
            sensor_record["profiles"].append(item)
        record["sensors"].append(sensor_record)

    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(json.dumps(record, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps(record, indent=2, ensure_ascii=False))
    print(f"Saved: {OUTPUT}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

