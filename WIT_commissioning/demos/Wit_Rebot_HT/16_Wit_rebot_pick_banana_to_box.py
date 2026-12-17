#!/usr/bin/env python3
"""识别香蕉和开放纸盒，以 HT 自适应夹爪几何抓取并放入盒中。"""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from WIT_tasks.pick import cli


if __name__ == "__main__":
    raise SystemExit(cli(16))
