#!/usr/bin/env python3
"""使用 YOLO 选中香蕉并由 GraspNet 生成六自由度抓取姿态。"""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from WIT_tasks.pick import cli


if __name__ == "__main__":
    raise SystemExit(cli(17))
