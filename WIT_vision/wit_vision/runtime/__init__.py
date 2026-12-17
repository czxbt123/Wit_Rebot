"""Runtime-facing helpers that do not depend on OpenCV or camera SDKs."""

import os

from .robot_pose import RobotPose, WitdRobotPoseSource, WitdSnapshotClient, stationary_pair

__all__ = [
    "RobotPose",
    "WitdRobotPoseSource",
    "WitdSnapshotClient",
    "require_standalone_grasp",
    "stationary_pair",
]


def require_standalone_grasp() -> None:
    """Never let a legacy browser terminal silently launch a second controller."""
    for key in ("WTZN_ROS_SESSION_ID", "WTZN_WEB_ENDPOINT"):
        if key in os.environ:
            raise RuntimeError(
                f"检测到旧版网页终端变量 {key}，抓取已停止。"
                "请退出旧会话，在独立终端启动原生或 ROS 2 抓取 Demo。"
            )
