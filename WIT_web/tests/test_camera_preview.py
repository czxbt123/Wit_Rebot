from pathlib import Path
import sys

from backend.services.camera_preview import CameraPreview


def test_uvc_preview_uses_the_web_python_environment():
    source = Path(CameraPreview.__module__.replace(".", "/") + ".py")
    if not source.is_file():
        source = Path(__file__).parents[1] / "backend/services/camera_preview.py"
    text = source.read_text(encoding="utf-8")
    assert "sys.executable, str(self.helper)" in text
    assert '"/usr/bin/python3", str(self.helper)' not in text
    assert sys.executable


def test_scan_falls_back_to_sdk_device(monkeypatch, tmp_path):
    preview = CameraPreview(tmp_path)
    monkeypatch.setattr(Path, "is_dir", lambda self: False)
    monkeypatch.setattr(
        preview,
        "_sdk_devices",
        lambda: [{
            "id": "orbbec-sdk://2-2",
            "path": "orbbec-sdk://2-2",
            "node": "/dev/bus/usb/002/013",
            "label": "Orbbec Gemini Pro Plus SDK",
            "model": "Orbbec Gemini Pro Plus",
            "backend": "sdk",
            "serial": None,
            "usb_id": "2bc5:0614",
            "accessible": True,
            "occupied": False,
            "holders": [],
            "error": None,
        }],
    )

    scan = preview.scan()

    assert scan["state"] == "found"
    assert scan["devices"][0]["id"] == "orbbec-sdk://2-2"
    assert scan["devices"][0]["backend"] == "sdk"


def test_find_device_rejects_stale_uvc_selection(monkeypatch, tmp_path):
    preview = CameraPreview(tmp_path)
    monkeypatch.setattr(
        preview,
        "scan",
        lambda: {
            "state": "found",
            "devices": [{
                "id": "orbbec-sdk://2-2",
                "backend": "sdk",
                "accessible": True,
            }],
            "error": None,
        },
    )

    try:
        preview._find_device("/dev/v4l/by-id/stale-video-index0")
    except RuntimeError as error:
        assert "重新扫描" in str(error)
    else:
        raise AssertionError("stale camera selection was accepted")
