from __future__ import annotations

import numpy as np
import pytest

from WIT_mujoco.wit_mujoco.actions import JointSequence, interpolate_pose, sine_pose


def test_interpolation_has_exact_endpoints() -> None:
    start = np.zeros(6)
    goal = np.array([0.2, -0.3, 0.4, 0.0, 0.1, -0.2])
    np.testing.assert_allclose(interpolate_pose(start, goal, 0.0, 2.0), start)
    np.testing.assert_allclose(interpolate_pose(start, goal, 2.0, 2.0), goal)


def test_joint_sequence_reaches_each_end() -> None:
    points = np.array([[0.0, 0.0], [0.2, 0.4], [-0.1, 0.3]])
    sequence = JointSequence(points, segment_duration=1.0)
    np.testing.assert_allclose(sequence.sample(0.0), points[0])
    np.testing.assert_allclose(sequence.sample(1.0), points[1])
    np.testing.assert_allclose(sequence.sample(2.0), points[2])


def test_sine_pose_only_changes_selected_joint() -> None:
    center = np.zeros(6)
    target = sine_pose(center, joint_index=2, time_s=0.25, amplitude=0.3, frequency=1.0)
    assert target[2] == pytest.approx(0.3)
    np.testing.assert_allclose(np.delete(target, 2), 0.0)
