"""Exercise confirmation and subsequent RGB frames without a camera or robot."""

from types import SimpleNamespace
import sys
import time

import numpy as np
import pytest

from WIT_vision.yolo.tools import Wit_Rebot_banana_preview as preview
from wit_vision.preview_layout import split_view


def test_split_view_on_primary_monitor(monkeypatch):
    monitors = "0: +DP-1 1280/300x720/190+0+0\n1: +*HDMI-1 1920/450x1080/250+1280+0"
    monkeypatch.setenv("WIT_BANANA_SPLIT_VIEW", "1")
    monkeypatch.setattr("subprocess.check_output", lambda *a, **k: monitors)
    x, y, w, h = split_view(right=False)
    right, top, width, height = split_view(right=True)
    assert 1280 <= x < x + w <= right < right + width <= 3200
    assert (top, width, height) == (y, w, h)
    monkeypatch.delenv("WIT_BANANA_SPLIT_VIEW")
    assert split_view(right=False) is None


def test_confirmed_frame_is_immutable_and_preview_keeps_updating(tmp_path, monkeypatch):
    confirmed = tmp_path / "confirmed_rgbd.npz"
    (tmp_path / "observation.ready").touch()
    pictures = []
    depth = np.ones((64, 64), np.uint16)

    class Camera:
        serial_number = "replay"
        settings = {}
        index = 0

        def __enter__(self):
            return self

        def __exit__(self, *_):
            pass

        def read(self, _):
            self.index += 1
            assert self.index < 100
            time.sleep(.002)
            return SimpleNamespace(
                color_bgr=np.full((64, 64, 3), self.index, dtype=np.uint8),
                depth_mm=None if confirmed.exists() else depth,
            )

    def display(window, image):
        if confirmed.exists():
            pictures.append(int(image[0, 0, 0]))
            if len(pictures) == 4:
                (tmp_path / "preview.stop").touch()

    monkeypatch.setattr(sys, "argv", ["preview", str(tmp_path), "replay", "--auto-confirm"])
    monkeypatch.setattr(preview, "split_view", lambda **kw: None)
    monkeypatch.setattr(preview, "selected_camera_paths", lambda cfg: (None, None, None))
    monkeypatch.setattr(preview, "load_factory", lambda path: (np.eye(3), (64, 64), np.eye(4)))
    monkeypatch.setattr(preview, "open_camera", lambda path: Camera())
    monkeypatch.setattr(preview, "poll_terminal_action", lambda: None)
    monkeypatch.setattr(preview, "target_detector", lambda *a: SimpleNamespace(device="cpu"))
    monkeypatch.setattr(preview, "locate_banana", lambda *a: ([], (30, 30), None, None))
    for name in ("namedWindow", "resizeWindow", "waitKey", "getWindowProperty"):
        monkeypatch.setattr(preview.cv2, name, lambda *a: 1)
    monkeypatch.setattr(preview.cv2, "imshow", display)
    monkeypatch.setattr(preview.cv2, "imencode", lambda *a: pytest.fail("unexpected JPEG export"))
    assert preview.main() == 0
    assert len(set(pictures)) == 4
    with np.load(confirmed) as data:
        assert np.all(data["color_bgr"] < min(pictures))
        np.testing.assert_array_equal(data["depth_mm"], depth)
