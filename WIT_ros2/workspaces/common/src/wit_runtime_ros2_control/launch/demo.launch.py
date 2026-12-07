"""启动指定的 commissioning MoveIt 示例程序。"""

import os
from pathlib import Path
import shlex
import signal
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def _check_exit(event, context):
    if not context.is_shutdown and event.returncode not in (0, 130, -signal.SIGINT):
        raise RuntimeError(f"Demo 执行失败（退出码 {event.returncode}）")


def _launch_demo(context):
    candidates = (Path.cwd(), *Path(__file__).resolve().parents)
    if configured := os.environ.get("WIT_REBOT_ROOT"):
        candidates = (Path(configured).expanduser(),)
    marker = Path("WIT_commissioning/common/moveit_demo.py")
    root = next((path.resolve() for path in candidates if (path / marker).is_file()), None)
    if root is None:
        raise RuntimeError("找不到 Demo 入口，请设置 WIT_REBOT_ROOT")

    sys.path.insert(0, str(root))
    from WIT_commissioning.common.moveit_demo import active_demo_product, demo_script

    product = active_demo_product()
    script = demo_script(product.product_id, LaunchConfiguration("name").perform(context))
    ros_args = shlex.split(LaunchConfiguration("ros_args").perform(context))
    command = [os.environ.get("WIT_PYTHON_EXECUTABLE") or sys.executable, str(script), *ros_args]
    # 抓取使用项目的 Pinocchio 和相机 SDK，各自的 Python 环境负责装载依赖。
    if script.stem in {
        "14_Wit_rebot_pick_banana",
        "16_Wit_rebot_pick_banana_to_box",
    }:
        command = ["env", "-u", "PYTHONPATH", "-u", "LD_LIBRARY_PATH", *command, "--moveit"]
    # 文字示例可以从交互终端读取文本。
    terminal = shlex.quote(os.ctermid())
    command = [
        "bash", "-c",
        f'if ( : <{terminal} ) 2>/dev/null; then exec <{terminal} >{terminal} 2>&1; fi; exec "$@"',
        "wit-demo", *command,
    ]
    return [ExecuteProcess(
        cmd=command, cwd=str(root), output="screen",
        on_exit=_check_exit, sigterm_timeout="120",
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("name", description="编号程序名，例如 10_Wit_rebot_cartesian_sine"),
        DeclareLaunchArgument("ros_args", default_value="", description="原始 ROS 参数"),
        OpaqueFunction(function=_launch_demo),
    ])
