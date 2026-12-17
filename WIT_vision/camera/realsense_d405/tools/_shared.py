"""Run a camera-independent calibration tool from the legacy tool location."""

from __future__ import annotations

from pathlib import Path
import runpy


def run(name: str) -> None:
    tool = Path(__file__).resolve().parents[2] / "geminiproplus" / "tools" / name
    runpy.run_path(str(tool), run_name="__main__")
