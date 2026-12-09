#!/usr/bin/env python3

import os
import unittest

from WIT_vision.yolo.tools.Wit_Rebot_banana_preview import poll_terminal_action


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


if __name__ == "__main__":
    unittest.main()
