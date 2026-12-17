"""Desktop placement shared by the RGB viewer and the separate Open3D process."""

import os
import re
import subprocess


def _monitors():
    try:
        listing = subprocess.check_output(
            ["xrandr", "--listactivemonitors"], text=True, stderr=subprocess.DEVNULL, timeout=1
        )
    except (OSError, subprocess.SubprocessError):
        return []
    monitors = []
    for line in listing.splitlines():
        # xrandr includes the physical dimensions, e.g. 1920/344x1080/194+0+0.
        match = re.search(r"(\d+)(?:/\d+)?x(\d+)(?:/\d+)?([+-]\d+)([+-]\d+)", line)
        if match:
            width, height, left, top = map(int, match.groups())
            monitors.append(("*" in line, left, top, width, height))
    return monitors


def screen_at(x, y):
    for _, left, top, width, height in _monitors():
        if left <= x < left + width and top <= y < top + height:
            return width, height
    return None


def split_view(*, right):
    if os.environ.get("WIT_BANANA_SPLIT_VIEW") != "1":
        return None
    monitors = _monitors()
    if not monitors:
        return None
    _, x, y, width, height = max(monitors, key=lambda monitor: monitor[0])
    half = width // 2
    w = min(1280, half - 32)
    h = min(height - 120, round(w * 9 / 16))
    if w < 480 or h < 270:
        return None
    return x + (half if right else 0) + (half - w) // 2, y + (height - h) // 2, w, h
