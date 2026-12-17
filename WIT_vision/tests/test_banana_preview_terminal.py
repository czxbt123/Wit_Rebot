#!/usr/bin/env python3

import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from WIT_vision.yolo.tools.Wit_Rebot_banana_preview import (
    poll_terminal_action,
    selected_camera_paths,
)


class BananaPreviewTerminalTest(unittest.TestCase):
    @staticmethod
    def _action(payload):
        read_fd, write_fd = os.pipe()
        try:
            os.write(write_fd, payload)
            with os.fdopen(read_fd, "r", encoding="utf-8") as stream:
                read_fd = -1
                return poll_terminal_action(stream)
        finally:
            if read_fd >= 0:
                os.close(read_fd)
            os.close(write_fd)

    def test_blank_line_confirms(self):
        self.assertEqual(self._action(b"\n"), "confirm")

    def test_q_cancels(self):
        self.assertEqual(self._action(b"q\n"), "cancel")

    def test_unrelated_text_is_ignored(self):
        self.assertIsNone(self._action(b"hello\n"))

    def test_live_camera_paths_follow_selected_camera_wrapper(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory).resolve()
            with patch.dict(os.environ, {"WIT_CAMERA_ROOT": str(root)}):
                config, factory, intrinsics = selected_camera_paths(
                    {"camera": {}}
                )
            self.assertEqual(config, root / "config/camera.yaml")
            self.assertEqual(factory, root / "calibration/factory_rgbd.yaml")
            self.assertEqual(intrinsics, root / "calibration/intrinsics.yaml")


if __name__ == "__main__":
    unittest.main()
