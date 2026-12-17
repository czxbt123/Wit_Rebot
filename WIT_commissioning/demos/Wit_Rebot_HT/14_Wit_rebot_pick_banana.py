#!/usr/bin/env python3
"""用当前 RGB-D 相机在观察位识别香蕉，以指尖 TCP 软夹取。"""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from WIT_tasks.pick import cli


if __name__ == "__main__":
    raise SystemExit(cli(14))
