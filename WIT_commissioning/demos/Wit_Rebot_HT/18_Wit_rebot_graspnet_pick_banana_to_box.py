#!/usr/bin/env python3
"""使用 GraspNet 抓取香蕉，放入同帧识别的开放纸盒并返回观察位。"""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from WIT_tasks.pick import cli


if __name__ == "__main__":
    raise SystemExit(cli(18))
