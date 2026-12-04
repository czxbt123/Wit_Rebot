#!/usr/bin/env python3
"""启动正逆运动学仿真或实机运动。"""

from importlib.util import find_spec
import os
from pathlib import Path
import sys


if __name__ == "__main__":
    root = Path(__file__).resolve().parents[2]
    sys.path.insert(0, str(root))
    if find_spec("yaml") is None:
        python = root / "miniforge3/envs/wit-rebot/bin/python"
        if os.access(python, os.X_OK) and python.resolve() != Path(sys.executable).resolve():
            os.execv(str(python), [str(python), __file__, *sys.argv[1:]])
        raise SystemExit("缺少 PyYAML，请用已安装项目依赖的 wit-rebot 环境运行。")
    from WIT_commissioning.common.kinematics import main

    raise SystemExit(main())
