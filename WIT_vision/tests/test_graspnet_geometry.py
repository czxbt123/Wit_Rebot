import numpy as np

from graspnet.wit_graspnet.geometry import (
    SupportPlane,
    adjust_grasp_depths_for_tcp_mesh,
    crop_local_context,
    deproject_depth,
    deproject_depth_through_color_mask,
    filter_foreground_depth_layer,
    filter_environment_above_support,
    filter_grasps_by_target_distance,
    remove_statistical_outliers,
    sample_target_weighted_context,
    semantic_grasp_occupancy,
    split_target_environment,
    fit_support_plane,
    support_grasp_metrics,
    scale_intrinsics,
    transform_grasp_array,
)
from graspnet.wit_graspnet.runtime import GraspNetRuntime


def test_scale_depth_intrinsics_to_1280x800():
    intrinsic = np.array([[478.0, 0.0, 325.0], [0.0, 478.0, 203.0], [0.0, 0.0, 1.0]])
    scaled = scale_intrinsics(intrinsic, (640, 400), (1280, 800))
    assert np.allclose(scaled, [[956.0, 0.0, 650.0], [0.0, 956.0, 406.0], [0.0, 0.0, 1.0]])


def test_deproject_center_pixel_points_forward():
    depth = np.zeros((3, 3), dtype=np.float32)
    depth[1, 1] = 1000.0
    intrinsic = np.array([[100.0, 0.0, 1.0], [0.0, 100.0, 1.0], [0.0, 0.0, 1.0]])
    points = deproject_depth(depth, intrinsic, 0.1, 2.0)
    assert np.allclose(points, [[0.0, 0.0, 1.0]])


def test_transform_grasp_pose():
    grasp = np.zeros((1, 17), dtype=np.float64)
    grasp[0, 4:13] = np.eye(3).reshape(-1)
    grasp[0, 13:16] = [1.0, 2.0, 3.0]
    transform = np.eye(4)
    transform[:3, 3] = [0.1, -0.2, 0.3]
    result = transform_grasp_array(grasp, transform)
    assert np.allclose(result[0, 13:16], [1.1, 1.8, 3.3])
    assert np.allclose(result[0, 4:13].reshape(3, 3), np.eye(3))


def test_color_mask_selects_corresponding_depth_point():
    depth = np.full((3, 3), 1000.0, dtype=np.float32)
    intrinsic = np.array([[100.0, 0.0, 1.0], [0.0, 100.0, 1.0], [0.0, 0.0, 1.0]])
    color_mask = np.zeros((3, 3), dtype=bool)
    color_mask[1, 1] = True
    points = deproject_depth_through_color_mask(
        depth,
        intrinsic,
        intrinsic,
        np.zeros(5),
        np.eye(4),
        color_mask,
        0.1,
        2.0,
    )
    assert points.shape == (1, 3)
    assert np.allclose(points[0], [0.0, 0.0, 1.0])


def test_foreground_depth_filter_removes_far_background_layer():
    near = np.column_stack((np.zeros(600), np.zeros(600), np.linspace(0.485, 0.505, 600)))
    bridge = np.column_stack((np.zeros(20), np.zeros(20), np.linspace(0.515, 0.535, 20)))
    far = np.column_stack((np.zeros(300), np.zeros(300), np.linspace(0.55, 0.565, 300)))
    filtered, diagnostics = filter_foreground_depth_layer(
        np.vstack((near, bridge, far)).astype(np.float32)
    )
    assert diagnostics["applied"] is True
    assert filtered[:, 2].max() < 0.52
    assert len(filtered) >= 590


def test_foreground_depth_filter_keeps_single_continuous_layer():
    points = np.column_stack(
        (np.zeros(500), np.zeros(500), np.linspace(0.45, 0.52, 500))
    ).astype(np.float32)
    filtered, diagnostics = filter_foreground_depth_layer(points)
    assert diagnostics["applied"] is False
    assert np.array_equal(filtered, points)


def test_foreground_depth_filter_counts_a_far_layer_split_across_bins():
    # Regression from banana_ka2z1_k6: the table pixels comprised more than 5%
    # of the selected cloud, but their peak was split across adjacent 5 mm bins
    # (74 + 218).  The former per-bin 5% gate was 230 and therefore left the
    # table attached to the banana/fixture foreground layer.
    near_counts = [869, 402, 502, 383, 361, 496, 369, 568, 168, 126]
    near = np.concatenate(
        [np.full(count, 0.4775 + index * 0.005) for index, count in enumerate(near_counts)]
    )
    far = np.concatenate((np.full(74, 0.5775), np.full(218, 0.5825)))
    z = np.concatenate((near, far))
    points = np.column_stack((np.zeros_like(z), np.zeros_like(z), z)).astype(np.float32)

    filtered, diagnostics = filter_foreground_depth_layer(points)

    assert diagnostics["applied"] is True
    assert diagnostics["second_layer_points"] == len(far)
    assert len(filtered) == len(near)
    assert filtered[:, 2].max() < 0.53


def test_local_context_crop_keeps_target_neighborhood():
    scene = np.array([[0.0, 0.0, 0.5], [0.05, 0.0, 0.5], [0.4, 0.0, 0.5]])
    target = np.array([[0.0, 0.0, 0.5], [0.01, 0.0, 0.5]])
    cropped, center = crop_local_context(scene, target, 0.1)
    assert len(cropped) == 2
    assert np.allclose(center, [0.005, 0.0, 0.5])


def test_statistical_outlier_filter_removes_isolated_point():
    cluster = np.zeros((30, 3), dtype=np.float32)
    cluster[:, 0] = np.linspace(0.0, 0.01, len(cluster))
    points = np.vstack((cluster, [[1.0, 1.0, 1.0]])).astype(np.float32)
    filtered, removed = remove_statistical_outliers(points, 5, 1.0)
    assert removed == 1
    assert len(filtered) == 30


def test_grasp_target_distance_filter_rejects_far_candidate():
    grasps = np.zeros((2, 17), dtype=np.float64)
    grasps[:, 4:13] = np.tile(np.eye(3).reshape(1, 9), (2, 1))
    grasps[0, 13:16] = [0.0, 0.0, 0.5]
    grasps[1, 13:16] = [0.2, 0.0, 0.5]
    target = np.array([[0.01, 0.0, 0.5]], dtype=np.float32)
    filtered, distances = filter_grasps_by_target_distance(grasps, target, 0.04)
    assert len(filtered) == 1
    assert np.allclose(distances, [0.01, 0.19])


def test_runtime_nms_removes_nearby_parallel_jaw_duplicate():
    runtime = object.__new__(GraspNetRuntime)
    grasps = np.zeros((3, 17), dtype=np.float64)
    grasps[:, 4:13] = np.tile(np.eye(3).reshape(1, 9), (3, 1))
    grasps[:, 0] = [0.9, 0.8, 0.7]
    grasps[:, 13:16] = [
        [0.0, 0.0, 0.5],
        [0.005, 0.0, 0.5],
        [0.1, 0.0, 0.5],
    ]

    filtered, removed = runtime.non_maximum_suppression(grasps, 0.02, 25.0)

    assert removed == 1
    assert filtered[:, 0].tolist() == [0.9, 0.7]


def test_target_weighted_context_has_requested_composition():
    context = np.zeros((20, 3), dtype=np.float32)
    target = np.ones((10, 3), dtype=np.float32)

    sampled = sample_target_weighted_context(context, target, 100, 0.25, seed=3)

    assert sampled.shape == (100, 3)
    assert np.count_nonzero(np.all(sampled == 1.0, axis=1)) == 25


def test_support_plane_points_toward_target():
    x, y = np.meshgrid(np.linspace(-0.1, 0.1, 30), np.linspace(-0.1, 0.1, 30))
    environment = np.column_stack((x.ravel(), y.ravel(), np.zeros(x.size)))
    target = np.array([[0.0, 0.0, -0.03], [0.01, 0.0, -0.031]])

    plane = fit_support_plane(environment, target, seed=2)

    assert plane.inlier_count >= 800
    assert np.allclose(plane.normal, [0.0, 0.0, -1.0], atol=1e-6)
    assert abs(plane.target_height_m - 0.0305) < 1e-6


def test_support_filter_rejects_side_approach_and_low_fingers():
    plane = SupportPlane(
        np.array([0.0, 0.0, 1.0]), 0.0, 1000, 0.0, 0.03, 0.03
    )
    grasps = np.zeros((3, 17), dtype=np.float64)
    top_rotation = np.column_stack(
        ([0.0, 0.0, -1.0], [1.0, 0.0, 0.0], [0.0, -1.0, 0.0])
    )
    side_rotation = np.eye(3)
    grasps[:, 4:13] = np.stack((top_rotation, side_rotation, top_rotation)).reshape(3, 9)
    grasps[:, 1:4] = [0.05, 0.02, 0.01]
    grasps[:, 13:16] = [[0.0, 0.0, 0.04], [0.0, 0.0, 0.04], [0.0, 0.0, 0.01]]

    keep, angles, clearance = support_grasp_metrics(
        grasps, plane, 30.0, 0.003, 0.06, 0.02, 0.01
    )

    assert keep.tolist() == [True, False, False]
    assert angles[0] < 1e-6
    assert clearance[2] < 0.003


def test_support_filter_can_allow_two_millimetres_of_soft_contact():
    plane = SupportPlane(
        np.array([0.0, 0.0, 1.0]), 0.0, 1000, 0.0, 0.03, 0.03
    )
    grasp = np.zeros((1, 17), dtype=np.float64)
    grasp[0, 1:4] = [0.05, 0.02, 0.01]
    grasp[0, 4:13] = np.column_stack(
        ([0.0, 0.0, -1.0], [1.0, 0.0, 0.0], [0.0, -1.0, 0.0])
    ).reshape(9)
    grasp[0, 13:16] = [0.0, 0.0, 0.009]

    keep, _, clearance = support_grasp_metrics(
        grasp, plane, 45.0, -0.002, 0.06, 0.02, 0.01
    )

    assert np.isclose(clearance[0], -0.001)
    assert keep.tolist() == [True]


def test_support_filter_keeps_oblique_but_rejects_horizontal_approach():
    plane = SupportPlane(
        np.array([0.0, 0.0, 1.0]), 0.0, 1000, 0.0, 0.03, 0.03
    )
    grasps = np.zeros((2, 17), dtype=np.float64)
    angle = np.deg2rad(60.0)
    oblique = np.column_stack(
        (
            [np.sin(angle), 0.0, -np.cos(angle)],
            [0.0, 1.0, 0.0],
            [np.cos(angle), 0.0, np.sin(angle)],
        )
    )
    horizontal = np.eye(3)
    grasps[:, 1:4] = [0.05, 0.02, 0.01]
    grasps[:, 4:13] = np.stack((oblique, horizontal)).reshape(2, 9)
    grasps[:, 13:16] = [0.0, 0.0, 0.05]

    keep, angles, _ = support_grasp_metrics(
        grasps, plane, 75.0, -1.0, 0.06, 0.02, 0.01
    )

    assert np.allclose(angles, [60.0, 90.0])
    assert keep.tolist() == [True, False]


def test_tcp_mesh_reduces_graspnet_insertion_to_support_clearance():
    plane = SupportPlane(
        np.array([0.0, 0.0, 1.0]), 0.0, 1000, 0.0, 0.018, 0.018
    )
    grasp = np.zeros((1, 17), dtype=np.float64)
    grasp[0, 1:4] = [0.06, 0.02, 0.03]
    grasp[0, 4:13] = np.column_stack(
        ([0.0, 0.0, -1.0], [1.0, 0.0, 0.0], [0.0, -1.0, 0.0])
    ).reshape(9)
    grasp[0, 13:16] = [0.0, 0.0, 0.018]
    pointed_finger = np.array(
        [[0.0, 0.0, -0.001], [0.0, 0.0, 0.001], [-0.08, 0.0, -0.01]]
    )
    base = np.array([[-0.10, 0.0, -0.02], [-0.08, 0.0, 0.02]])

    adjusted, keep, clearances, requested = adjust_grasp_depths_for_tcp_mesh(
        grasp,
        plane,
        pointed_finger,
        pointed_finger,
        base,
        tip_length_m=0.10,
        minimum_clearance_m=-0.002,
        minimum_insertion_m=0.003,
    )

    assert np.allclose(requested, [0.03])
    assert np.allclose(adjusted[:, 3], [0.020])
    assert np.allclose(clearances, [-0.002])
    assert keep.tolist() == [True]


def test_semantic_occupancy_rejects_support_inside_jaws():
    grasp = np.zeros((1, 17), dtype=np.float64)
    grasp[0, 1:4] = [0.06, 0.04, 0.02]
    grasp[0, 4:13] = np.eye(3).reshape(9)
    target = np.tile([[0.0, 0.0, 0.0]], (25, 1))
    environment = np.tile([[0.0, 0.01, 0.0]], (3, 1))

    keep, target_counts, environment_counts = semantic_grasp_occupancy(
        grasp, target, environment, 0.06, 20, 2
    )

    assert keep.tolist() == [False]
    assert target_counts.tolist() == [25]
    assert environment_counts.tolist() == [3]


def test_support_band_is_not_treated_as_a_raised_obstacle():
    plane = SupportPlane(
        np.array([0.0, 0.0, 1.0]), 0.0, 1000, 0.0, 0.018, 0.018
    )
    environment = np.array(
        [[0.0, 0.0, 0.0], [0.0, 0.0, 0.004], [0.0, 0.0, 0.006]]
    )

    raised, ignored = filter_environment_above_support(environment, plane, 0.005)

    assert ignored == 2
    assert np.allclose(raised, [[0.0, 0.0, 0.006]])


def test_split_target_environment_removes_target_surface():
    scene = np.array([[0.0, 0.0, 0.5], [0.1, 0.0, 0.5]])
    target = np.array([[0.0, 0.0, 0.5]])
    environment = split_target_environment(scene, target, 0.004)
    assert np.allclose(environment, [[0.1, 0.0, 0.5]])




def test_adaptive_context_bounds_outliers_and_collision_radius():
    from graspnet.tools.Wit_Rebot_infer import adaptive_radii

    cfg = dict(radius_m=0.06, collision_radius_m=0.15,
               adaptive=dict(min_radius_m=0.035, max_radius_m=0.06,
                             step_m=0.005, minimum_candidates=4))
    target = np.zeros((101, 3))
    target[:, 0] = np.linspace(-0.042, 0.042, 101)
    target[-1] = 1
    assert adaptive_radii(target, cfg) == [0.04, 0.035, 0.045, 0.06]
    assert adaptive_radii(target * 3, cfg) == [0.06, 0.055]
    assert adaptive_radii(target * 0.1, cfg) == [0.035, 0.04, 0.06]
    cfg["collision_radius_m"] = 0.04
    with np.testing.assert_raises(ValueError):
        adaptive_radii(target, cfg)
