from __future__ import annotations

from pathlib import Path
import sys

import numpy as np
import pytest


ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "WIT_vision"))

from wit_vision.grasping.ordinary_geometry import (  # noqa: E402
    AdaptiveInsertion,
    TargetHeightBand,
    adaptive_fingertip_insertion,
    bounded_oblique_contact_descent,
    estimate_local_support_height,
    fingertip_tcp_from_pinch,
    lift_tcp_for_front_mesh_clearance,
    local_target_section,
    local_target_section_from_pixels,
    lower_tcp_to_front_mesh_clearance,
    oblique_leading_edge_lowering,
    robust_target_height_band,
    target_pinch_height,
)


def _horizontal_layer(rng, height, count, scale=0.04):
    return np.column_stack(
        (
            rng.uniform(-scale, scale, count),
            rng.uniform(-scale, scale, count),
            rng.normal(height, 0.0005, count),
        )
    )


def test_local_support_recovers_table_below_visible_upper_skin() -> None:
    rng = np.random.default_rng(31)
    target = _horizontal_layer(rng, 0.018, 1200, 0.018)
    target[:, 2] += rng.uniform(-0.003, 0.003, len(target))
    table = _horizontal_layer(rng, 0.0, 5000)
    visible = robust_target_height_band(target, [0, 0, 1], 0.0)

    support = estimate_local_support_height(
        table, target, [0, 0, 1], 0.0, visible
    )
    object_band = TargetHeightBand(support.height_m, visible.top_m)

    assert support.height_m == pytest.approx(0.0, abs=0.001)
    assert object_band.span_m == pytest.approx(0.021, abs=0.002)
    assert target_pinch_height(object_band, 0.5) == pytest.approx(0.0105, abs=0.0015)


def test_local_support_prefers_pedestal_top_over_table() -> None:
    rng = np.random.default_rng(32)
    target = _horizontal_layer(rng, 0.050, 1200, 0.018)
    target[:, 2] += rng.uniform(-0.002, 0.002, len(target))
    table = _horizontal_layer(rng, 0.0, 3500)
    pedestal = _horizontal_layer(rng, 0.030, 2200, 0.025)
    visible = robust_target_height_band(target, [0, 0, 1], 0.0)

    support = estimate_local_support_height(
        np.vstack((table, pedestal)), target, [0, 0, 1], 0.0, visible
    )

    assert support.height_m == pytest.approx(0.030, abs=0.001)


def test_target_height_uses_segmented_object_not_pedestal() -> None:
    rng = np.random.default_rng(7)
    banana = np.column_stack(
        (
            rng.normal(0.0, 0.03, 2000),
            rng.normal(0.0, 0.01, 2000),
            rng.uniform(0.030, 0.052, 2000),
        )
    )
    # A small amount of mask-edge contamination from the table must not turn
    # the table-to-banana distance into the banana's own thickness.
    contamination = np.column_stack(
        (
            rng.normal(0.0, 0.01, 30),
            rng.normal(0.0, 0.01, 30),
            rng.normal(0.0, 0.0005, 30),
        )
    )
    band = robust_target_height_band(
        np.vstack((banana, contamination)),
        np.array([0.0, 0.0, 1.0]),
        0.0,
        lower_quantile=0.05,
        upper_quantile=0.95,
    )

    assert band.bottom_m == pytest.approx(0.030, abs=0.002)
    assert band.top_m == pytest.approx(0.052, abs=0.002)
    assert band.span_m == pytest.approx(0.022, abs=0.003)
    assert target_pinch_height(band, 0.5) == pytest.approx(0.041, abs=0.002)


def test_local_target_section_ignores_higher_curved_object_ends() -> None:
    rng = np.random.default_rng(41)
    local = np.column_stack(
        (
            rng.normal(0.0, 0.002, 500),
            rng.normal(0.0, 0.002, 500),
            rng.normal(0.0225, 0.0005, 500),
        )
    )
    raised_ends = np.column_stack(
        (
            rng.choice((-1.0, 1.0), 1200) * rng.uniform(0.025, 0.050, 1200),
            rng.normal(0.0, 0.004, 1200),
            rng.normal(0.0280, 0.0007, 1200),
        )
    )

    section = local_target_section(
        np.vstack((local, raised_ends)),
        np.array([0.0, 0.0, 1.0]),
        0.0,
        np.array([0.0, 0.0, 0.0225]),
        initial_radius_m=0.005,
        maximum_radius_m=0.015,
        minimum_points=40,
    )

    assert section.top_m == pytest.approx(0.0233, abs=0.001)
    assert section.radius_m == pytest.approx(0.005)
    assert section.point_count >= 40


def test_local_target_pixel_section_matches_reviewed_grasp_point() -> None:
    local = np.array(
        [[0.0, 0.0, 0.022 + 0.0001 * index] for index in range(10)]
    )
    raised = np.array(
        [[0.03, 0.0, 0.030 + 0.0001 * index] for index in range(20)]
    )
    cloud = np.vstack((local, raised))
    pixels = np.vstack(
        (
            np.column_stack((np.linspace(99.0, 101.0, 10), np.full(10, 50.0))),
            np.column_stack((np.linspace(130.0, 150.0, 20), np.full(20, 50.0))),
        )
    )

    section = local_target_section_from_pixels(
        cloud,
        pixels,
        np.array([100.0, 50.0]),
        np.array([0.0, 0.0, 1.0]),
        0.0,
        initial_radius_px=2.0,
        maximum_radius_px=10.0,
        minimum_points=8,
    )

    assert section.top_m == pytest.approx(0.022855, abs=0.0002)
    assert section.radius_px == pytest.approx(2.0)


@pytest.mark.parametrize(
    ("approach", "expected_insertion_m"),
    [
        ([0.0, 0.0, -1.0], 0.006),
        ([np.sqrt(0.75), 0.0, -0.5], 0.012),
        ([1.0, 0.0, 0.0], 0.018),
    ],
)
def test_insertion_increases_as_approach_tilts(
    approach: list[float], expected_insertion_m: float
) -> None:
    insertion = adaptive_fingertip_insertion(
        pinch_height_m=0.041,
        target_bottom_height_m=0.030,
        approach=np.asarray(approach),
        support_normal=np.array([0.0, 0.0, 1.0]),
        requested_insertion_m=0.018,
        minimum_normal_clearance_m=0.005,
    )

    assert insertion.applied_m == pytest.approx(expected_insertion_m)
    tcp = fingertip_tcp_from_pinch(
        np.array([0.0, 0.0, 0.041]), np.asarray(approach), insertion
    )
    assert tcp[2] >= 0.035 - 1e-12


def test_floating_target_translation_does_not_change_local_grasp_geometry() -> None:
    cloud = np.array(
        [[0.0, 0.0, value] for value in np.linspace(0.030, 0.052, 1000)]
    )
    normal = np.array([0.0, 0.0, 1.0])
    first = robust_target_height_band(cloud, normal, 0.0)
    second = robust_target_height_band(
        cloud + np.array([0.2, -0.1, 0.4]), normal, 0.0
    )

    assert second.span_m == pytest.approx(first.span_m)
    assert target_pinch_height(second, 0.5) - second.bottom_m == pytest.approx(
        target_pinch_height(first, 0.5) - first.bottom_m
    )


def test_front_finger_width_adds_tilt_dependent_normal_lift() -> None:
    # A 20 mm wide/thick front envelope centred on the TCP. At zero roll its
    # width is tangent to the support and needs no extra lift. Rolling the hand
    # 45 degrees makes one outer corner lower than the centreline TCP.
    vertices = np.array(
        [
            [0.0, y, z]
            for y in (-0.010, 0.010)
            for z in (-0.010, 0.010)
        ]
    )
    tcp = np.array([0.0, 0.0, 0.005])
    normal = np.array([0.0, 0.0, 1.0])
    identity_tcp, identity_lift, _ = lift_tcp_for_front_mesh_clearance(
        tcp,
        np.eye(3),
        vertices,
        normal,
        0.0,
        local_support_height_m=0.0,
        minimum_clearance_m=-0.005,
    )
    angle = np.deg2rad(45.0)
    rotation_x = np.array(
        [
            [1.0, 0.0, 0.0],
            [0.0, np.cos(angle), -np.sin(angle)],
            [0.0, np.sin(angle), np.cos(angle)],
        ]
    )
    tilted_tcp, tilted_lift, minimum_before = lift_tcp_for_front_mesh_clearance(
        tcp,
        rotation_x,
        vertices,
        normal,
        0.0,
        local_support_height_m=0.0,
        minimum_clearance_m=-0.005,
    )

    assert identity_lift == pytest.approx(0.0)
    assert identity_tcp[2] == pytest.approx(tcp[2])
    assert minimum_before == pytest.approx(0.005 - np.sqrt(2.0) * 0.010)
    assert tilted_lift == pytest.approx(np.sqrt(2.0) * 0.010 - 0.010)
    assert tilted_tcp[2] > identity_tcp[2]


def test_oblique_front_face_span_lowers_tcp_but_vertical_does_not() -> None:
    normal = np.array([0.0, 0.0, 1.0])
    vertical, vertical_angle = oblique_leading_edge_lowering(
        np.array([0.0, 0.0, -1.0]), normal, 0.040
    )
    angle = np.deg2rad(10.0)
    oblique, oblique_angle = oblique_leading_edge_lowering(
        np.array([np.sin(angle), 0.0, -np.cos(angle)]), normal, 0.040
    )

    assert vertical == pytest.approx(0.0)
    assert vertical_angle == pytest.approx(0.0)
    assert oblique == pytest.approx(0.040 * np.sin(angle))
    assert oblique_angle == pytest.approx(10.0)


def test_oblique_contact_descent_is_zero_vertical_and_bounded_when_tilted() -> None:
    assert bounded_oblique_contact_descent(0.0, 0.70, 0.007) == pytest.approx(0.0)
    assert bounded_oblique_contact_descent(0.004, 0.70, 0.007) == pytest.approx(0.0028)
    assert bounded_oblique_contact_descent(0.020, 0.70, 0.007) == pytest.approx(0.007)


def test_front_mesh_lowers_to_configured_contact_clearance() -> None:
    vertices = np.array([[0.0, 0.0, 0.0], [-0.02, 0.01, 0.01]])
    tcp, lowering, minimum_before = lower_tcp_to_front_mesh_clearance(
        np.array([0.0, 0.0, 0.003]),
        np.eye(3),
        vertices,
        np.array([0.0, 0.0, 1.0]),
        0.0,
        local_support_height_m=0.0,
        target_clearance_m=-0.0035,
    )

    assert minimum_before == pytest.approx(0.003)
    assert lowering == pytest.approx(0.0065)
    assert tcp[2] == pytest.approx(-0.0035)


def test_invalid_or_flat_target_is_rejected() -> None:
    with pytest.raises(ValueError, match="height"):
        robust_target_height_band(
            np.zeros((100, 3)),
            np.array([0.0, 0.0, 1.0]),
            0.0,
        )

    with pytest.raises(ValueError, match="non-negative"):
        adaptive_fingertip_insertion(
            pinch_height_m=0.02,
            target_bottom_height_m=0.01,
            approach=np.array([0.0, 0.0, -1.0]),
            support_normal=np.array([0.0, 0.0, 1.0]),
            requested_insertion_m=-0.01,
            minimum_normal_clearance_m=0.0,
        )
