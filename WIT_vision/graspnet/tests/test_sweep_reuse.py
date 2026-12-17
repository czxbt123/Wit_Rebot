from pathlib import Path

import numpy as np
import pytest
from wit_vision.grasping.collision import CollisionSweep


def test_candidate_reuse_resets_scene_and_preserves_finger_checks():
    urdf = Path(__file__).resolve().parents[3] / "WIT_description/urdf/Wit_Rebot_HT.urdf"
    q = np.zeros(6)
    first = {"support_plane_base": {"normal": [0, 0, 1], "offset_m": 0},
             "waypoints": [{"name": "grasp", "base_from_tcp": np.eye(4)}]}
    reused = CollisionSweep(urdf, first, {}, {}, 0.02)
    reused.minimum_support_clearance_m = -0.003
    reused.reset_candidate({}, {}, 0.08)
    assert reused.plane is None and reused.obstacles == []
    assert reused.minimum_support_clearance_m == float("inf")
    fresh = CollisionSweep(urdf, {}, {}, {}, 0.08)
    assert reused.check([q, q]) == fresh.check([q, q])
    colliding = np.array([0.3468, 1.4808, 0.2643, -0.8625, -0.6327, -0.019])
    with pytest.raises(RuntimeError, match="self-collision"):
        reused.check([colliding, colliding])


def test_simulator_departure_checks_actual_segment_and_rejects_persistent_contact():
    from WIT_vision.graspnet.tools.Wit_Rebot_grasp_execute import _initial_clearance

    urdf = Path(__file__).resolve().parents[3] / "WIT_description/urdf/Wit_Rebot_HT.urdf"
    sweep = CollisionSweep(urdf, {}, {}, {}, 0.095)
    folded = np.array([0, 0, 0, -0.00512, 0, 0.000001])
    waypoint = {"observation": np.array([0.021293, 0.735831, 1.031664, -0.78854, -0.006283, 0]),
                "pregrasp": folded}
    simulator = "mujoco@127.0.0.1:9765"
    assert _initial_clearance(sweep, folded, waypoint, simulator) == 0.0005
    with pytest.raises(RuntimeError, match="self-collision"):
        _initial_clearance(sweep, folded, waypoint, None)
    with pytest.raises(RuntimeError, match="self-collision"):
        _initial_clearance(sweep, folded, {"observation": folded}, simulator)
