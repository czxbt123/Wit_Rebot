#!/usr/bin/env python3
"""绘制英文或 SVG 轮廓。"""

from pathlib import Path
import sys

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
    from WIT_commissioning.common.moveit_demo import run_demo

    raise SystemExit(run_demo("wit_rebot_ht_v1", __file__))
