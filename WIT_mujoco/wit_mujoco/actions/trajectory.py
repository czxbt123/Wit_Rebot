"""动作例程使用的平滑关节轨迹。"""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np


def _smoothstep(progress: float) -> float:
    value = float(np.clip(progress, 0.0, 1.0))
    return value * value * (3.0 - 2.0 * value)


def interpolate_pose(start: np.ndarray, goal: np.ndarray, time_s: float, duration: float) -> np.ndarray:
    """使用零首尾速度的三次曲线插值两组关节角。"""
    if duration <= 0:
        raise ValueError("轨迹持续时间必须大于0")
    start_array = np.asarray(start, dtype=float)
    goal_array = np.asarray(goal, dtype=float)
    if start_array.shape != goal_array.shape:
        raise ValueError("起点和终点维度必须一致")
    blend = _smoothstep(time_s / duration)
    return start_array + blend * (goal_array - start_array)


def sine_pose(
    center: np.ndarray,
    joint_index: int,
    time_s: float,
    amplitude: float,
    frequency: float,
) -> np.ndarray:
    """在中心姿态上生成一个关节的正弦目标。"""
    if frequency <= 0:
        raise ValueError("正弦频率必须大于0")
    target = np.asarray(center, dtype=float).copy()
    if joint_index < 0 or joint_index >= target.size:
        raise IndexError("正弦关节索引越界")
    target[joint_index] += amplitude * math.sin(2.0 * math.pi * frequency * time_s)
    return target


@dataclass(frozen=True)
class JointSequence:
    """等时长的多段平滑关节轨迹。"""

    waypoints: np.ndarray
    segment_duration: float

    def __post_init__(self) -> None:
        points = np.asarray(self.waypoints, dtype=float)
        if points.ndim != 2 or len(points) < 2:
            raise ValueError("多点轨迹至少需要两个等维关节目标")
        if self.segment_duration <= 0:
            raise ValueError("每段轨迹时间必须大于0")
        object.__setattr__(self, "waypoints", points)

    @property
    def duration(self) -> float:
        return (len(self.waypoints) - 1) * self.segment_duration

    def sample(self, time_s: float) -> np.ndarray:
        if time_s <= 0:
            return self.waypoints[0].copy()
        if time_s >= self.duration:
            return self.waypoints[-1].copy()
        segment = min(int(time_s / self.segment_duration), len(self.waypoints) - 2)
        local_time = time_s - segment * self.segment_duration
        return interpolate_pose(
            self.waypoints[segment],
            self.waypoints[segment + 1],
            local_time,
            self.segment_duration,
        )
