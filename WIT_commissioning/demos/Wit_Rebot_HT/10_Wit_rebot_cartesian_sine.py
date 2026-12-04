#!/usr/bin/env python3
"""笛卡尔正弦。"""

from pathlib import Path
import sys

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
    from WIT_commissioning.common.moveit_demo import run_demo

    raise SystemExit(run_demo("panthera_ht_rebot_v1", __file__))
