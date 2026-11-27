#!/usr/bin/env python3
"""在同一 POS_VEL 会话中手动切换 HT 的关节原点和水瓶点。"""

from __future__ import annotations

import sys
from pathlib import Path

_REPOSITORY_ROOT = Path(__file__).resolve().parents[2]
if str(_REPOSITORY_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPOSITORY_ROOT))

from WIT_commissioning.common.witd_launcher import active_profile
from WIT_commissioning.console.kinematics_console import (
    load_console_config,
    run_real,
)

# 水瓶示教点的 J1–J6 关节位置，单位 rad，与之前实际测试的目标一致。
BOTTLE_JOINTS_RAD = (-0.14, 1.73, 1.64, -0.60, 0.17, -0.06)


def main() -> int:
    try:
        if active_profile().get("product") != "PANTHERA_HT_V1":
            raise RuntimeError("水瓶示教点只适用于 Panthera-HT。")
        config = load_console_config()
        print("两点测试：1 = 关节原点，2 = 水瓶示教点。")
        return run_real("posvel", config, two_point_target_rad=BOTTLE_JOINTS_RAD)
    except (OSError, RuntimeError, ValueError) as error:
        print(f"两点测试启动失败：{error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
