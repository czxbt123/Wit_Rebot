import json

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


def test_wit_rebot_ht_grasp_sweep_checks_self_collision_and_scene_boxes():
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
    with pytest.raises(RuntimeError, match="sampled robot self-collision"):
        sweep.check(
            [colliding, home], initial_penetration_tolerance_m=0.0005
        )

    # Real feedback at the folded home pose can place the collision meshes
    # about 0.2 mm across their shared boundary.  A one-sample escape is safe,
    # while the same path remains rejected without the explicit tolerance.
    near_home = np.array([
        -0.00125663704, 0.0, 0.0, -0.00565486681,
        0.00439823, -0.00439823,
    ])
    ready = np.array([
        0.0226194672, 0.735761046, 1.02981406,
        -0.787911475, -0.00691150455, 0.0,
    ])
    with pytest.raises(RuntimeError, match="link2_1 with link5_0"):
        sweep.check([near_home, ready])
    assert sweep.check(
        [near_home, ready], initial_penetration_tolerance_m=0.0005
    ) > 0
    with pytest.raises(ValueError, match="initial penetration tolerance"):
        sweep.check([home, home], initial_penetration_tolerance_m=0.0006)

    scene = {"scene_boxes": [
        {"name": "fixture", "center_m": [0.06, 0, 0.02], "size_m": [0.04] * 3},
    ]}
    sweep = CollisionSweep(urdf, {}, {}, scene, 0.05)
    with pytest.raises(RuntimeError, match="sampled scene collision.*fixture"):
        sweep.check([home, home])


def test_gripper_contact_detection_waits_until_planned_opening():
    from WIT_vision.graspnet.tools.Wit_Rebot_grasp_execute import (
        _minimum_contact_travel,
        _preopen_motor,
    )

    gripper = {"motor_closed": 0.0, "motor_open": 2.0}
    preopen, _ = _preopen_motor(gripper, 0.058)
    travel, source = _minimum_contact_travel(gripper, preopen, 0.028)

    assert travel == pytest.approx(0.6)
    assert source == "nominal opening estimate"

    gripper["contact_detection_lead_rad"] = 0.12
    travel, source = _minimum_contact_travel(gripper, preopen, 0.028)
    assert travel == pytest.approx(0.48)
    assert source == "nominal opening estimate"


def test_grasp_executor_requires_complete_optional_placement_path(tmp_path):
    from WIT_vision.graspnet.tools.Wit_Rebot_grasp_execute import _load_plan

    source = tmp_path / "grasp.json"
    source.write_text("{}", encoding="utf-8")
    plan = {
        "planning_success": True,
        "source_grasp_result": str(source),
        "current_arm_joints_rad": [0.0] * 6,
        "waypoints": [
            {"name": name, "arm_joints_rad": [0.0] * 6}
            for name in ("pregrasp", "grasp", "lift", "place_transport")
        ],
    }
    path = tmp_path / "plan.json"
    path.write_text(json.dumps(plan), encoding="utf-8")

    with pytest.raises(ValueError, match="placement plan is incomplete"):
        _load_plan(path)

    for name in ("place_approach", "place_release", "place_retreat"):
        plan["waypoints"].append(
            {"name": name, "arm_joints_rad": [0.0] * 6}
        )
    path.write_text(json.dumps(plan), encoding="utf-8")

    _, waypoints = _load_plan(path)
    assert all(
        name in waypoints
        for name in (
            "place_transport",
            "place_approach",
            "place_release",
            "place_retreat",
        )
    )


def test_ready_pose_holds_until_operator_requests_safe_home(monkeypatch):
    from WIT_vision.graspnet.tools import Wit_Rebot_grasp_execute as executor

    events = []
    monkeypatch.setattr("builtins.input", lambda: events.append("enter"))
    monkeypatch.setattr(
        executor,
        "_safe_stop",
        lambda console: events.append(("safe_home", console)),
    )
    console = object()

    executor._hold_ready_then_safe_home(console)

    assert events == ["enter", ("safe_home", console)]


def test_simple_dm_reachability_adjustment_uses_full_sweep_policy(
    monkeypatch, tmp_path
):
    """A simple-DM wrist adjustment must not require the stricter cloud file."""
    from types import SimpleNamespace

    from WIT_vision.graspnet.tools import Wit_Rebot_grasp_plan_preview as planner

    candidate = {"rank": 1, "score": 0.8, "width_m": 0.05}
    monkeypatch.setattr(
        planner, "candidate_to_camera_tcp", lambda _: np.eye(4)
    )
    monkeypatch.setattr(
        planner,
        "orientation_perturbations",
        lambda *_: [("tilt_10", np.eye(3), {"tilt_magnitude_deg": 10.0})],
    )

    result = SimpleNamespace(q=np.zeros(6))

    def successful_attempt(*args, **kwargs):
        return {
            "candidate": candidate,
            "candidate_rank": 1,
            "candidate_score": 0.8,
            "orientation_variant": "tilt_10",
            "orientation_source": kwargs["orientation_source"],
            "adjustment": kwargs["adjustment"],
            "safety_recheck": None,
            "solved": [
                {"result": result},
                {"result": result},
                {"result": result},
            ],
            "success": True,
            "cost": 1.0,
        }

    monkeypatch.setattr(planner, "_make_attempt", successful_attempt)
    accepted, statistics = planner._search_adjusted_orientation(
        [candidate],
        {},
        tmp_path / "capture-that-does-not-exist.json",
        {},
        np.eye(4),
        np.eye(4),
        np.eye(4),
        np.array([0.0, 0.0, 1.0]),
        object(),
        np.zeros(6),
        0.06,
        0.06,
        0.005,
        simple_dm=True,
    )

    assert len(accepted) == 1
    assert accepted[0]["orientation_source"] == "reachability_adjusted_simple_dm"
    assert statistics["simple_dm_geometric_recheck_skipped"] is True
    assert statistics["accepted_orientations"][0]["safety_policy"] == (
        "full_robot_collision_sweep"
    )


def test_complete_front_mesh_disables_duplicate_oblique_tcp_lowering(monkeypatch):
    from WIT_vision.graspnet.tools import Wit_Rebot_grasp_plan_preview as planner

    monkeypatch.setattr(
        planner, "candidate_to_camera_tcp", lambda _: np.eye(4)
    )
    angle = np.deg2rad(20.0)
    rotation = np.column_stack(
        (
            [np.sin(angle), 0.0, -np.cos(angle)],
            [0.0, 1.0, 0.0],
            [np.cos(angle), 0.0, np.sin(angle)],
        )
    )
    document = {
        "statistics": {
            "pinch_center_depth_frame_m": [0.0, 0.0, 0.042],
            "planned_pinch_height_over_support_m": 0.042,
            "target_bottom_height_over_support_m": 0.030,
            "target_local_support_height_over_plane_m": 0.030,
            "requested_fingertip_insertion_m": 0.018,
            "minimum_fingertip_normal_clearance_m": 0.005,
            "oblique_front_face_span_m": 0.040,
            "oblique_additional_descent_gain": 0.70,
            "oblique_additional_descent_maximum_m": 0.007,
            "minimum_front_mesh_clearance_from_target_bottom_m": 0.002,
        },
        "target": {"support_surface": {"offset": 0.0}},
    }

    _, diagnostics = planner._camera_tcp_for_orientation(
        {},
        rotation,
        document,
        np.eye(4),
        np.array([0.0, 0.0, 1.0]),
        0.005,
        np.array([[0.0, 0.0, 0.0]]),
    )

    assert diagnostics["estimated_oblique_front_face_lowering_m"] > 0.013
    assert diagnostics["oblique_front_face_lowering_m"] == pytest.approx(0.0)
    assert diagnostics["oblique_additional_contact_descent_m"] == pytest.approx(0.0)
    assert diagnostics["front_mesh_minimum_height_after_lift_m"] >= 0.032
    assert diagnostics["front_mesh_contact_lowering_m"] == pytest.approx(0.0)


def test_tabletop_task_pose_measures_jaw_alignment_and_approach():
    from WIT_vision.graspnet.tools import Wit_Rebot_grasp_plan_preview as planner

    # Long object axis is +X, therefore a natural parallel-jaw closing axis is
    # +Y. The approach is straight down toward a +Z support normal.
    target = np.array(
        [[x, y, 0.02] for x in np.linspace(-0.08, 0.08, 20)
         for y in (-0.01, 0.01)],
        dtype=float,
    )
    _, short_axis = planner._tabletop_task_axes(
        target, np.array([0.0, 0.0, 1.0])
    )
    camera_from_tcp = np.eye(4)
    camera_from_tcp[:3, :3] = np.column_stack(
        ([0.0, 0.0, -1.0], short_axis, [1.0, 0.0, 0.0])
    )
    metrics = planner._task_pose_metrics(
        {"camera_from_tcp": camera_from_tcp},
        np.eye(4),
        np.array([0.0, 0.0, 1.0]),
        np.array([1.0, 0.0, 0.0]),
        short_axis,
        -0.08,
        0.08,
    )

    assert metrics["approach_angle_from_support_normal_deg"] == pytest.approx(0.0)
    assert metrics["closing_axis_error_from_target_short_axis_deg"] == pytest.approx(0.0)
    assert metrics["longitudinal_fraction"] == pytest.approx(0.5)


def test_automatic_selector_prefers_natural_pose_over_shorter_joint_path():
    from WIT_vision.graspnet.tools import Wit_Rebot_grasp_plan_preview as planner

    common = {
        "candidate_score": 0.10,
        "candidate_rank": 1,
        "kinematic_metrics": {"minimum_joint_limit_margin_rad": 1.0},
    }
    awkward_short_path = {
        **common,
        "cost": 2.48,
        "adjustment": {"roll_deg": 150.0, "tilt_magnitude_deg": 14.1},
        "task_pose_metrics": {
            "approach_angle_from_support_normal_deg": 59.8,
            "closing_axis_error_from_target_short_axis_deg": 53.8,
            "longitudinal_fraction": 0.5,
            "maximum_approach_angle_deg": 60.0,
            "maximum_closing_axis_error_deg": 55.0,
        },
    }
    natural_longer_path = {
        **common,
        "candidate_rank": 2,
        "cost": 3.78,
        "adjustment": {"roll_deg": -15.0, "tilt_magnitude_deg": 20.0},
        "task_pose_metrics": {
            "approach_angle_from_support_normal_deg": 53.5,
            "closing_axis_error_from_target_short_axis_deg": 20.8,
            "longitudinal_fraction": 0.5,
            "maximum_approach_angle_deg": 60.0,
            "maximum_closing_axis_error_deg": 55.0,
        },
    }

    selected = min(
        [awkward_short_path, natural_longer_path],
        key=planner._natural_attempt_key,
    )

    assert selected is natural_longer_path
    assert (
        planner._natural_attempt_cost(natural_longer_path)["total"]
        < planner._natural_attempt_cost(awkward_short_path)["total"]
    )


def test_grasp_tcp_can_shift_from_object_tip_to_longitudinal_center():
    from WIT_vision.graspnet.tools import Wit_Rebot_grasp_plan_preview as planner

    target = np.array(
        [[x, y, 0.02] for x in np.linspace(-0.08, 0.08, 41)
         for y in (-0.01, 0.01)],
        dtype=float,
    )
    pose = np.eye(4)
    pose[:3, 3] = [-0.075, 0.0, 0.02]
    shifted, distance = planner._shift_tcp_to_target_longitudinal_fraction(
        pose,
        np.eye(4),
        target,
        np.array([1.0, 0.0, 0.0]),
        0.5,
        0.060,
    )

    assert distance == pytest.approx(0.060)
    assert shifted[0, 3] == pytest.approx(-0.015)


def test_late_nms_only_suppresses_poses_near_validated_paths():
    from WIT_vision.graspnet.tools import Wit_Rebot_grasp_plan_preview as planner

    post = {"nms_translation_threshold_m": 0.02, "nms_rotation_threshold_deg": 25}
    pose = np.eye(4)
    assert not planner._covered_by_validated_pose(pose, [], post)
    validated = [{"camera_from_tcp": pose}]
    symmetric = np.diag([1., -1., -1., 1.])
    assert planner._covered_by_validated_pose(symmetric, validated, post)
    symmetric[0, 3] = 0.03
    assert not planner._covered_by_validated_pose(symmetric, validated, post)
    opposite = np.diag([-1., -1., 1., 1.])
    assert not planner._covered_by_validated_pose(opposite, validated, post)
