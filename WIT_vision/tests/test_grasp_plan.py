import numpy as np
import pytest

from wit_vision.grasping import (
    candidate_to_camera_tcp,
    evaluate_grasp_safety,
    make_grasp_waypoints,
    orientation_perturbations,
    safe_color_candidates,
    select_safe_color_candidate,
)


def test_selector_never_falls_back_to_diagnostic_candidates():
    result = {
        "frames": {
            "color_optical_frame": [],
            "diagnostic_after_nms_color_optical_frame": [{"rank": 1}],
        }
    }

    with pytest.raises(RuntimeError, match="no safe"):
        select_safe_color_candidate(result)


def test_selector_returns_requested_safe_rank():
    expected = {"rank": 2, "score": 0.5}
    result = {"frames": {"color_optical_frame": [{"rank": 1}, expected]}}

    assert select_safe_color_candidate(result, rank=2) is expected


def test_safe_candidates_are_sorted_and_never_use_diagnostic_results():
    first = {"rank": 1, "score": 0.4}
    second = {"rank": 2, "score": 0.8}
    result = {
        "frames": {
            "color_optical_frame": [second, first],
            "diagnostic_after_nms_color_optical_frame": [
                {"rank": 0, "score": 1.0}
            ],
        }
    }

    assert safe_color_candidates(result) == [first, second]


def test_orientation_search_is_bounded_and_contains_known_local_adjustment():
    perturbations = orientation_perturbations(45.0, 10.0)
    by_name = {name: metadata for name, _, metadata in perturbations}

    assert "adjusted_ty+0_tz+30_roll+15" in by_name
    assert all(item["tilt_magnitude_deg"] <= 45.0 for item in by_name.values())


def test_adjusted_grasp_safety_accepts_target_and_rejects_finger_obstacle():
    # Gripper local +X approaches world -Z. TCP is 50 mm above a z=0 support.
    rotation = np.array(
        [[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]]
    )
    tcp = np.array([0.0, 0.0, 0.05])
    target_local = np.array(
        [
            [x, y, z]
            for x in (-0.04, -0.02)
            for y in (-0.01, 0.01)
            for z in (-0.005, 0.005)
        ]
    )
    target_world = target_local @ rotation.T + tcp
    fingertip_local = np.array(
        [[-0.01, -0.025, -0.01], [-0.01, 0.025, 0.01], [0.0, 0.0, 0.0]]
    )
    common = dict(
        rotation_depth=rotation,
        tcp_depth=tcp,
        width_m=0.04,
        height_m=0.04,
        target_points=target_world,
        fingertip_vertices=fingertip_local,
        support_normal=np.array([0.0, 0.0, 1.0]),
        support_offset=0.0,
        maximum_approach_angle_deg=75.0,
        minimum_clearance_m=-0.003,
        finger_length_m=0.089,
        finger_height_m=0.04,
        finger_width_m=0.012,
        minimum_target_points=4,
        maximum_environment_points=0,
    )

    safe = evaluate_grasp_safety(
        environment_points=np.empty((0, 3)),
        **common,
    )
    assert safe.safe

    # One raised non-target point lies inside the left finger volume.
    obstacle_local = np.array([[-0.02, 0.025, 0.0]])
    unsafe = evaluate_grasp_safety(
        environment_points=obstacle_local @ rotation.T + tcp,
        **common,
    )
    assert not unsafe.safe
    assert unsafe.reason == "finger_environment_collision"


def test_candidate_depth_advances_fingertip_tcp_along_approach():
    candidate = {
        "rotation": np.eye(3).tolist(),
        "translation_m": [0.1, 0.2, 0.3],
        "depth_m": 0.02,
    }

    camera_from_tcp = candidate_to_camera_tcp(candidate)

    assert np.allclose(camera_from_tcp[:3, 3], [0.12, 0.2, 0.3])


def test_waypoints_retreat_against_approach_and_lift_from_support():
    identity = np.eye(4)
    waypoints = make_grasp_waypoints(
        identity,
        identity,
        identity,
        identity,
        np.array([0.0, 0.0, 1.0]),
        pregrasp_distance_m=0.08,
        lift_distance_m=0.10,
    )

    assert np.allclose(waypoints.base_from_tcp_grasp[:3, 3], [0.0, 0.0, 0.0])
    assert np.allclose(
        waypoints.base_from_tcp_pregrasp[:3, 3], [-0.08, 0.0, 0.0]
    )
    assert np.allclose(waypoints.base_from_tcp_lift[:3, 3], [0.0, 0.0, 0.10])


def test_panthera_grasp_sweep_checks_self_collision_and_scene_boxes():
    from pathlib import Path

    from wit_vision.grasping.collision import CollisionSweep

    urdf = (Path(__file__).resolve().parents[2]
            / "WIT_description/urdf/Wit_Rebot_HT.urdf")
    home = np.zeros(6)
    sweep = CollisionSweep(urdf, {}, {}, {}, 0.05)
    assert len(sweep.geometry.collisionPairs) > 0
    assert sweep.check([home, home]) > 0
    colliding = np.array([0.3468, 1.4808, 0.2643, -0.8625, -0.6327, -0.019])
    with pytest.raises(RuntimeError, match="sampled robot self-collision"):
        sweep.check([colliding, colliding])

    scene = {"scene_boxes": [
        {"name": "fixture", "center_m": [0.06, 0, 0.02], "size_m": [0.04] * 3},
    ]}
    sweep = CollisionSweep(urdf, {}, {}, scene, 0.05)
    with pytest.raises(RuntimeError, match="sampled scene collision.*fixture"):
        sweep.check([home, home])
