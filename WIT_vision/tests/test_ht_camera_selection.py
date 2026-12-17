from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

from WIT_commissioning.common import camera_selection
from WIT_commissioning.common.camera_selection import (
    calibration_serial,
    probe_selected_camera_identity,
    require_calibration_serial,
    selected_ht_camera,
    verify_selected_camera_usb,
)
from WIT_commissioning.common.witd_launcher import active_payload


def _write_yaml(path: Path, value: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(yaml.safe_dump(value, sort_keys=False), encoding="utf-8")


def _usb_device(
    root: Path,
    name: str,
    vendor: str,
    product: str,
    serial: str,
    speed: str = "5000",
) -> None:
    device = root / name
    device.mkdir(parents=True)
    for filename, value in {
        "idVendor": vendor,
        "idProduct": product,
        "serial": serial,
        "product": name,
        "speed": speed,
    }.items():
        (device / filename).write_text(value + "\n", encoding="ascii")


def _selection(tmp_path: Path, device: dict, *, directory: str = "camera_a"):
    accessories = tmp_path / "accessories.yaml"
    vision = tmp_path / "vision"
    _write_yaml(
        accessories,
        {
            "camera": {"enabled": 1, "model": "test_camera"},
            "camera_profiles": {
                "test_camera": {
                    "camera_directory": directory,
                    "payload": "test_payload",
                    "frame": "camera_link",
                    "mass_kg": 0.1,
                    "center_of_mass_m": [0.0, 0.0, 0.0],
                    "inertia_kg_m2": [[0.0, 0.0, 0.0]] * 3,
                }
            },
        },
    )
    _write_yaml(vision / directory / "config/camera.yaml", {"device": device})
    return selected_ht_camera(accessories, vision)


def test_selected_camera_directory_comes_from_accessory_profile(tmp_path: Path):
    selection = _selection(
        tmp_path,
        {"vendor_id": "0x8086", "product_id": "0x0b5b"},
        directory="replaceable_backend",
    )
    assert selection.model == "test_camera"
    assert selection.root.name == "replaceable_backend"
    assert selection.payload_profile["payload"] == "test_payload"


def test_unique_same_model_camera_does_not_require_fixed_serial(tmp_path: Path):
    selection = _selection(
        tmp_path,
        {
            "vendor_id": "0x8086",
            "product_id": "0x0b5b",
            "serial": "",
            "require_usb_speed_mbps": 5000,
        },
    )
    sysfs = tmp_path / "sysfs"
    _usb_device(sysfs, "d405", "8086", "0b5b", "CUSTOMER-SERIAL")
    detected = verify_selected_camera_usb(selection, sysfs)
    assert detected.serial == "CUSTOMER-SERIAL"


def test_composite_camera_requires_both_usb_functions(tmp_path: Path):
    selection = _selection(
        tmp_path,
        {
            "vendor_id": "0x2bc5",
            "depth_product_id": "0x0614",
            "color_product_id": "0x0511",
            "require_usb_speed_mbps": 5000,
        },
    )
    sysfs = tmp_path / "sysfs"
    _usb_device(sysfs, "depth", "2bc5", "0614", "SERIAL")
    with pytest.raises(RuntimeError, match="0511"):
        verify_selected_camera_usb(selection, sysfs)
    _usb_device(sysfs, "color", "2bc5", "0511", "SERIAL")
    assert verify_selected_camera_usb(selection, sysfs).serial == "SERIAL"


def test_calibration_identity_uses_sdk_serial_not_usb_descriptor(
    tmp_path: Path, monkeypatch
):
    selection = _selection(
        tmp_path,
        {"vendor_id": "0x8086", "product_id": "0x0b5b"},
    )
    monkeypatch.setattr(
        camera_selection.subprocess,
        "run",
        lambda *args, **kwargs: SimpleNamespace(
            returncode=0,
            stdout=(
                'WIT_CAMERA_IDENTITY={"backend":"realsense_d405",'
                '"serial":"SDK-SERIAL"}\n'
            ),
        ),
    )
    identity = probe_selected_camera_identity(selection)
    assert identity.serial == "SDK-SERIAL"


def test_calibration_identity_is_per_physical_camera(tmp_path: Path):
    intrinsics = tmp_path / "intrinsics.yaml"
    _write_yaml(intrinsics, {"device": {"serial": "CAMERA-A"}})
    assert calibration_serial(_write_and_load(intrinsics)) == "CAMERA-A"
    assert require_calibration_serial(intrinsics, "CAMERA-A", "彩色内参")
    with pytest.raises(RuntimeError, match="CAMERA-A.*CAMERA-B"):
        require_calibration_serial(intrinsics, "CAMERA-B", "彩色内参")


def _write_and_load(path: Path) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def test_active_camera_and_runtime_payload_share_one_selection():
    camera = selected_ht_camera()
    _, payload = active_payload()
    assert payload["payload"] == camera.payload_profile["payload"]
    assert payload["frame"] == camera.payload_profile["frame"]
    assert payload["mass_kg"] == pytest.approx(
        float(camera.payload_profile["mass_kg"])
    )
