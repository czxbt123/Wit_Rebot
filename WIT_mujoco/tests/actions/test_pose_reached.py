from __future__ import annotations

import numpy as np
import pytest

from WIT_mujoco.wit_mujoco.actions import SimulationRunner, interpolate_pose


@pytest.mark.parametrize(
    ("product_id", "goal"),
    [
        ("dm_rebot_v1", np.array([0.0, -0.2, -0.3, 0.0, 0.0, 0.0])),
        ("panthera_ht_rebot_v1", np.array([0.0, 0.2, 0.3, 0.0, 0.0, 0.0])),
    ],
)
def test_smooth_action_reaches_goal(product_id: str, goal: np.ndarray) -> None:
    runner = SimulationRunner(product_id)
    assert runner.controller is not None
    start = runner.controller.current_positions(runner.data)

    def update(time_s, session):
        session.controller.set_target(interpolate_pose(start, goal, time_s, 0.5))

    runner.run(1.0, update=update, viewer=False)
    np.testing.assert_allclose(runner.arm_positions(), goal, atol=0.015)
