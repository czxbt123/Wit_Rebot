"""Object and local-support geometry for ordinary RGB-D pinch grasps.

A single RGB-D view sees mainly the object's upper skin, not its hidden
physical bottom.  The segmented cloud provides the visible top while nearby
non-target height layers recover the table, fixture or shelf supporting it.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class TargetHeightBand:
    """Robust target bounds measured along a support-normal direction."""

    bottom_m: float
    top_m: float

    @property
    def span_m(self) -> float:
        return self.top_m - self.bottom_m


@dataclass(frozen=True)
class AdaptiveInsertion:
    """Safe fingertip insertion for one approach direction."""

    requested_m: float
    applied_m: float
    inward_normal_cosine: float
    available_normal_clearance_m: float


@dataclass(frozen=True)
class LocalSupportEstimate:
    """Nearest dense support layer surrounding the target footprint."""

    height_m: float
    inlier_count: int
    rmse_m: float
    nearby_point_count: int


@dataclass(frozen=True)
class LocalTargetSection:
    """Visible target height measured around the selected grasp cross-section."""

    top_m: float
    point_count: int
    radius_m: float | None = None
    radius_px: float | None = None


def robust_target_height_band(
    target_cloud: np.ndarray,
    support_normal: np.ndarray,
    support_offset_m: float,
    *,
    lower_quantile: float = 0.05,
    upper_quantile: float = 0.95,
    minimum_span_m: float = 0.003,
) -> TargetHeightBand:
    """Measure the segmented object's robust visible lower and upper surfaces.

    Heights remain expressed relative to the fitted support plane so they are
    easy to log and transform, but their *difference* and midpoint do not
    assume the object touches that plane.
    """

    points = np.asarray(target_cloud, dtype=np.float64)
    normal = np.asarray(support_normal, dtype=np.float64).reshape(-1)
    if points.ndim != 2 or points.shape[1] != 3 or len(points) < 20:
        raise ValueError("target cloud must contain at least 20 XYZ points")
    if normal.shape != (3,) or not np.all(np.isfinite(normal)):
        raise ValueError("support normal must contain three finite values")
    norm = float(np.linalg.norm(normal))
    if norm < 1e-9:
        raise ValueError("support normal must be non-zero")
    if not 0.0 <= lower_quantile < upper_quantile <= 1.0:
        raise ValueError("target height quantiles must satisfy 0 <= low < high <= 1")
    if not np.isfinite(minimum_span_m) or minimum_span_m <= 0.0:
        raise ValueError("minimum target height span must be positive")

    normal /= norm
    heights = points @ normal + float(support_offset_m)
    heights = heights[np.isfinite(heights)]
    if len(heights) < 20:
        raise ValueError("target cloud has too few finite support-normal heights")
    bottom, top = np.quantile(heights, [lower_quantile, upper_quantile])
    band = TargetHeightBand(float(bottom), float(top))
    if band.span_m < minimum_span_m:
        raise ValueError(
            f"segmented target height is only {band.span_m * 1000.0:.2f} mm"
        )
    return band


def local_target_section(
    target_cloud: np.ndarray,
    support_normal: np.ndarray,
    support_offset_m: float,
    section_center: np.ndarray,
    *,
    initial_radius_m: float = 0.005,
    maximum_radius_m: float = 0.015,
    upper_quantile: float = 0.95,
    minimum_points: int = 40,
) -> LocalTargetSection:
    """Measure the visible surface at the selected grasp cross-section.

    Curved objects such as bananas can be several millimetres higher at their
    ends than at the point selected for grasping.  A whole-mask upper
    quantile therefore gives the wrong local thickness.  This function uses
    support-plane distance around the selected grasp ray and expands the
    neighbourhood only when the depth sampling is sparse.
    """

    points = np.asarray(target_cloud, dtype=np.float64)
    normal = np.asarray(support_normal, dtype=np.float64).reshape(-1)
    center = np.asarray(section_center, dtype=np.float64).reshape(-1)
    if points.ndim != 2 or points.shape[1] != 3 or len(points) < 20:
        raise ValueError("target cloud must contain at least 20 XYZ points")
    if normal.shape != (3,) or center.shape != (3,):
        raise ValueError("support normal and section center must contain three values")
    if not np.all(np.isfinite(normal)) or not np.all(np.isfinite(center)):
        raise ValueError("support normal and section center must be finite")
    norm = float(np.linalg.norm(normal))
    if norm < 1e-9:
        raise ValueError("support normal must be non-zero")
    normal /= norm
    if not 0.001 <= initial_radius_m <= maximum_radius_m <= 0.050:
        raise ValueError("local target radii must satisfy 1 mm <= initial <= maximum <= 50 mm")
    if not 0.5 <= upper_quantile < 1.0:
        raise ValueError("local target upper quantile must be within [0.5, 1.0)")
    if minimum_points < 10:
        raise ValueError("local target minimum points must be at least 10")

    displacement = points - center
    planar = displacement - np.outer(displacement @ normal, normal)
    distances = np.linalg.norm(planar, axis=1)
    radius = float(initial_radius_m)
    selected = points[distances <= radius]
    while len(selected) < minimum_points and radius < maximum_radius_m - 1e-12:
        radius = min(float(maximum_radius_m), radius * 1.5)
        selected = points[distances <= radius]
    if len(selected) < minimum_points:
        raise RuntimeError(
            f"local target cross-section has only {len(selected)} points; "
            f"need {minimum_points} within {maximum_radius_m * 1000.0:.1f} mm"
        )
    heights = selected @ normal + float(support_offset_m)
    heights = heights[np.isfinite(heights)]
    if len(heights) < minimum_points:
        raise RuntimeError("local target cross-section has too few finite heights")
    return LocalTargetSection(
        top_m=float(np.quantile(heights, upper_quantile)),
        point_count=int(len(heights)),
        radius_m=radius,
    )


def local_target_section_from_pixels(
    target_cloud: np.ndarray,
    projected_pixels: np.ndarray,
    grasp_pixel: np.ndarray,
    support_normal: np.ndarray,
    support_offset_m: float,
    *,
    initial_radius_px: float = 2.0,
    maximum_radius_px: float = 10.0,
    upper_quantile: float = 0.95,
    minimum_points: int = 8,
) -> LocalTargetSection:
    """Measure target height from depth samples around the reviewed image point.

    Pixel-space selection is intentional: the user reviews the red cross in
    the RGB image, and perspective means a 3-D cylinder around an arbitrarily
    chosen ray depth is not equivalent to that image location.
    """

    points = np.asarray(target_cloud, dtype=np.float64)
    pixels = np.asarray(projected_pixels, dtype=np.float64)
    center = np.asarray(grasp_pixel, dtype=np.float64).reshape(-1)
    normal = np.asarray(support_normal, dtype=np.float64).reshape(-1)
    if points.ndim != 2 or points.shape[1] != 3 or len(points) < 20:
        raise ValueError("target cloud must contain at least 20 XYZ points")
    if pixels.shape != (len(points), 2):
        raise ValueError("projected pixels must contain one UV pair per target point")
    if center.shape != (2,) or normal.shape != (3,):
        raise ValueError("grasp pixel and support normal have invalid dimensions")
    if not np.all(np.isfinite(center)) or not np.all(np.isfinite(normal)):
        raise ValueError("grasp pixel and support normal must be finite")
    normal_norm = float(np.linalg.norm(normal))
    if normal_norm < 1e-9:
        raise ValueError("support normal must be non-zero")
    normal /= normal_norm
    if not 0.5 <= initial_radius_px <= maximum_radius_px <= 100.0:
        raise ValueError("local pixel radii must satisfy 0.5 <= initial <= maximum <= 100")
    if not 0.5 <= upper_quantile < 1.0:
        raise ValueError("local target upper quantile must be within [0.5, 1.0)")
    if minimum_points < 4:
        raise ValueError("local target minimum points must be at least 4")

    finite = np.all(np.isfinite(pixels), axis=1)
    distances = np.linalg.norm(pixels - center, axis=1)
    radius = float(initial_radius_px)
    selected = points[finite & (distances <= radius)]
    while len(selected) < minimum_points and radius < maximum_radius_px - 1e-12:
        radius = min(float(maximum_radius_px), radius * 1.5)
        selected = points[finite & (distances <= radius)]
    if len(selected) < minimum_points:
        raise RuntimeError(
            f"local target image section has only {len(selected)} points; "
            f"need {minimum_points} within {maximum_radius_px:.1f} px"
        )
    heights = selected @ normal + float(support_offset_m)
    heights = heights[np.isfinite(heights)]
    if len(heights) < minimum_points:
        raise RuntimeError("local target image section has too few finite heights")
    return LocalTargetSection(
        top_m=float(np.quantile(heights, upper_quantile)),
        point_count=int(len(heights)),
        radius_px=radius,
    )


def target_pinch_height(
    band: TargetHeightBand,
    target_enclosure_fraction: float,
    *,
    bias_m: float = 0.0,
) -> float:
    """Return the desired pinch height within an estimated physical band.

    ``target_enclosure_fraction`` is measured from the target top.  A value of
    0.5 therefore selects the midpoint between the recovered local support and
    the robust visible top.
    """

    fraction = float(target_enclosure_fraction)
    if not 0.0 < fraction < 1.0:
        raise ValueError("target enclosure fraction must be within (0, 1)")
    height = band.bottom_m + (1.0 - fraction) * band.span_m + float(bias_m)
    if not np.isfinite(height):
        raise ValueError("target pinch height must be finite")
    return height


def estimate_local_support_height(
    environment_cloud: np.ndarray,
    target_cloud: np.ndarray,
    support_normal: np.ndarray,
    support_offset_m: float,
    visible_band: TargetHeightBand,
    *,
    planar_search_radius_m: float = 0.025,
    histogram_bin_m: float = 0.002,
    plane_tolerance_m: float = 0.003,
    minimum_inliers: int = 80,
    minimum_object_height_m: float = 0.006,
    minimum_visible_span_ratio: float = 0.8,
) -> LocalSupportEstimate:
    """Estimate the surface immediately supporting a partly occluded object.

    A one-view depth image normally sees only the object's upper skin, so the
    lowest segmented point is not its physical bottom.  Environment points
    close to the target's *planar footprint* are grouped by support-normal
    height.  The highest sufficiently dense, planar layer below the visible
    target is selected.  This resolves to the table for a table-top object and
    to a pedestal/fixture top when the object is raised.

    """

    environment = np.asarray(environment_cloud, dtype=np.float64)
    target = np.asarray(target_cloud, dtype=np.float64)
    normal = np.asarray(support_normal, dtype=np.float64).reshape(-1)
    if environment.ndim != 2 or environment.shape[1] != 3 or len(environment) < 3:
        raise ValueError("environment cloud must contain at least three XYZ points")
    if target.ndim != 2 or target.shape[1] != 3 or len(target) < 20:
        raise ValueError("target cloud must contain at least 20 XYZ points")
    if normal.shape != (3,) or not np.all(np.isfinite(normal)):
        raise ValueError("support normal must contain three finite values")
    normal_norm = float(np.linalg.norm(normal))
    if normal_norm < 1e-9:
        raise ValueError("support normal must be non-zero")
    normal /= normal_norm
    if not 0.003 <= planar_search_radius_m <= 0.100:
        raise ValueError("local support search radius must be within [0.003, 0.100] m")
    if histogram_bin_m <= 0.0 or plane_tolerance_m <= 0.0:
        raise ValueError("local support bin and tolerance must be positive")
    if minimum_inliers < 10:
        raise ValueError("local support minimum inliers must be at least 10")
    if minimum_object_height_m <= 0.0 or not 0.0 < minimum_visible_span_ratio <= 1.0:
        raise ValueError("local support object-height constraints are invalid")
    target_planar = target - np.outer(target @ normal, normal)
    centered = target_planar - np.median(target_planar, axis=0)
    covariance = centered.T @ centered / max(1, len(centered) - 1)
    eigenvalues, eigenvectors = np.linalg.eigh(covariance)
    tangent_axes = eigenvectors[:, np.argsort(eigenvalues)[-2:]]
    target_uv = target_planar @ tangent_axes
    environment_uv = environment @ tangent_axes
    lower_uv = np.min(target_uv, axis=0) - float(planar_search_radius_m)
    upper_uv = np.max(target_uv, axis=0) + float(planar_search_radius_m)
    in_expanded_footprint = np.all(
        (environment_uv >= lower_uv) & (environment_uv <= upper_uv), axis=1
    )
    nearby = environment[in_expanded_footprint]
    if len(nearby) < minimum_inliers:
        raise RuntimeError(
            f"local support neighborhood has only {len(nearby)} points; "
            f"need {minimum_inliers}"
        )

    heights = nearby @ normal + float(support_offset_m)
    heights = heights[np.isfinite(heights)]
    minimum_separation = max(
        float(minimum_object_height_m),
        float(minimum_visible_span_ratio) * visible_band.span_m,
    )
    maximum_support_height = visible_band.top_m - minimum_separation
    heights = heights[heights <= maximum_support_height]
    if len(heights) < minimum_inliers:
        raise RuntimeError("no dense local support layer lies below the visible target")

    lower = np.floor(np.quantile(heights, 0.005) / histogram_bin_m) * histogram_bin_m
    upper = np.ceil(np.quantile(heights, 0.995) / histogram_bin_m) * histogram_bin_m
    edges = np.arange(lower, upper + histogram_bin_m * 1.1, histogram_bin_m)
    if len(edges) < 2:
        raise RuntimeError("local support height range is degenerate")
    counts, _ = np.histogram(heights, bins=edges)
    required = max(int(minimum_inliers), int(np.ceil(0.002 * len(heights))))
    candidates: list[LocalSupportEstimate] = []
    for index, count in enumerate(counts):
        if count < required:
            continue
        neighborhood = counts[max(0, index - 1):min(len(counts), index + 2)]
        if count < int(np.max(neighborhood)):
            continue
        center = 0.5 * (edges[index] + edges[index + 1])
        inliers = heights[np.abs(heights - center) <= plane_tolerance_m]
        if len(inliers) < required:
            continue
        height = float(np.median(inliers))
        rmse = float(np.sqrt(np.mean((inliers - height) ** 2)))
        if rmse > plane_tolerance_m:
            continue
        candidates.append(
            LocalSupportEstimate(height, len(inliers), rmse, len(nearby))
        )
    if not candidates:
        raise RuntimeError("no sufficiently planar local support layer was found")
    return max(candidates, key=lambda candidate: candidate.height_m)


def adaptive_fingertip_insertion(
    *,
    pinch_height_m: float,
    target_bottom_height_m: float,
    approach: np.ndarray,
    support_normal: np.ndarray,
    requested_insertion_m: float,
    minimum_normal_clearance_m: float,
) -> AdaptiveInsertion:
    """Limit insertion using the approach angle and target-local bottom.

    Local ``+X`` is the gripper approach direction.  Only its component toward
    the support consumes normal clearance.  A vertical top-down grasp has a
    cosine near one and is clamped most strongly; a slanted grasp may insert
    farther because the same physical length has a smaller downward
    projection.  Tangential or outward approaches may use the full requested
    insertion.
    """

    direction = np.asarray(approach, dtype=np.float64).reshape(-1)
    normal = np.asarray(support_normal, dtype=np.float64).reshape(-1)
    if direction.shape != (3,) or normal.shape != (3,):
        raise ValueError("approach and support normal must contain three values")
    if not np.all(np.isfinite(direction)) or not np.all(np.isfinite(normal)):
        raise ValueError("approach and support normal must be finite")
    direction_norm = float(np.linalg.norm(direction))
    normal_norm = float(np.linalg.norm(normal))
    if direction_norm < 1e-9 or normal_norm < 1e-9:
        raise ValueError("approach and support normal must be non-zero")
    direction /= direction_norm
    normal /= normal_norm

    requested = float(requested_insertion_m)
    clearance = float(minimum_normal_clearance_m)
    if not np.isfinite(requested) or requested < 0.0:
        raise ValueError("requested fingertip insertion must be non-negative")
    if not np.isfinite(clearance) or clearance < 0.0:
        raise ValueError("minimum normal clearance must be non-negative")

    inward_cosine = max(0.0, -float(direction @ normal))
    available = max(
        0.0,
        float(pinch_height_m) - float(target_bottom_height_m) - clearance,
    )
    if inward_cosine < 1e-6:
        applied = requested
    else:
        applied = min(requested, available / inward_cosine)
    return AdaptiveInsertion(
        requested_m=requested,
        applied_m=float(max(0.0, applied)),
        inward_normal_cosine=inward_cosine,
        available_normal_clearance_m=available,
    )


def fingertip_tcp_from_pinch(
    pinch_center: np.ndarray,
    approach: np.ndarray,
    insertion: AdaptiveInsertion,
) -> np.ndarray:
    """Translate a desired pinch point to the safely inserted fingertip TCP."""

    center = np.asarray(pinch_center, dtype=np.float64).reshape(-1)
    direction = np.asarray(approach, dtype=np.float64).reshape(-1)
    if center.shape != (3,) or direction.shape != (3,):
        raise ValueError("pinch centre and approach must contain three values")
    norm = float(np.linalg.norm(direction))
    if norm < 1e-9:
        raise ValueError("approach must be non-zero")
    return center + direction / norm * insertion.applied_m


def oblique_leading_edge_lowering(
    approach: np.ndarray,
    support_normal: np.ndarray,
    front_face_span_m: float,
) -> tuple[float, float]:
    """Return support-normal TCP lowering caused by an oblique front face.

    A parallel gripper has a finite front-face span rather than a point tip.
    Tilting that face by ``theta`` changes the leading-edge height by
    ``span * sin(theta)``.  The returned tuple is ``(lowering_m, tilt_deg)``.
    A vertical top-down approach has zero correction by construction.
    """

    direction = np.asarray(approach, dtype=np.float64).reshape(-1)
    normal = np.asarray(support_normal, dtype=np.float64).reshape(-1)
    if direction.shape != (3,) or normal.shape != (3,):
        raise ValueError("approach and support normal must contain three values")
    if not np.all(np.isfinite(direction)) or not np.all(np.isfinite(normal)):
        raise ValueError("approach and support normal must be finite")
    direction_norm = float(np.linalg.norm(direction))
    normal_norm = float(np.linalg.norm(normal))
    if direction_norm < 1e-9 or normal_norm < 1e-9:
        raise ValueError("approach and support normal must be non-zero")
    span = float(front_face_span_m)
    if not np.isfinite(span) or span < 0.0:
        raise ValueError("front face span must be non-negative")

    inward_cosine = np.clip(
        -float((direction / direction_norm) @ (normal / normal_norm)),
        0.0,
        1.0,
    )
    tilt_rad = float(np.arccos(inward_cosine))
    return span * float(np.sin(tilt_rad)), float(np.degrees(tilt_rad))


def bounded_oblique_contact_descent(
    leading_edge_lowering_m: float,
    gain: float,
    maximum_m: float,
) -> float:
    """Scale the tilt correction into a continuous, bounded extra descent."""

    lowering = float(leading_edge_lowering_m)
    scale = float(gain)
    maximum = float(maximum_m)
    if not all(np.isfinite(value) for value in (lowering, scale, maximum)):
        raise ValueError("oblique contact descent parameters must be finite")
    if lowering < 0.0 or scale < 0.0 or maximum < 0.0:
        raise ValueError("oblique contact descent parameters must be non-negative")
    return min(maximum, scale * lowering)


def lift_tcp_for_front_mesh_clearance(
    tcp: np.ndarray,
    rotation: np.ndarray,
    front_mesh_vertices: np.ndarray,
    support_normal: np.ndarray,
    support_offset_m: float,
    local_support_height_m: float,
    minimum_clearance_m: float,
) -> tuple[np.ndarray, float, float]:
    """Lift a TCP until the complete front finger envelope is clear.

    Unlike a point-TCP check, this projects every retained front-mesh vertex
    onto the support normal.  Finger thickness, jaw opening and orientation
    therefore contribute automatically to the required outward/Z shift.

    Returns ``(shifted_tcp, lift_m, minimum_height_before_lift_m)``.
    """

    position = np.asarray(tcp, dtype=np.float64).reshape(-1)
    orientation = np.asarray(rotation, dtype=np.float64)
    vertices = np.asarray(front_mesh_vertices, dtype=np.float64)
    normal = np.asarray(support_normal, dtype=np.float64).reshape(-1)
    if position.shape != (3,) or normal.shape != (3,):
        raise ValueError("TCP and support normal must contain three values")
    if orientation.shape != (3, 3):
        raise ValueError("finger orientation must be a 3x3 matrix")
    if vertices.ndim != 2 or vertices.shape[1] != 3 or not len(vertices):
        raise ValueError("front finger mesh must contain XYZ vertices")
    if not all(
        np.all(np.isfinite(value))
        for value in (position, orientation, vertices, normal)
    ):
        raise ValueError("front-mesh clearance inputs must be finite")
    normal_norm = float(np.linalg.norm(normal))
    if normal_norm < 1e-9:
        raise ValueError("support normal must be non-zero")
    normal /= normal_norm
    mesh_world = vertices @ orientation.T + position
    minimum_height = float(
        np.min(mesh_world @ normal + float(support_offset_m))
    )
    required_height = float(local_support_height_m) + float(minimum_clearance_m)
    lift_m = max(0.0, required_height - minimum_height)
    return position + normal * lift_m, lift_m, minimum_height


def lower_tcp_to_front_mesh_clearance(
    tcp: np.ndarray,
    rotation: np.ndarray,
    front_mesh_vertices: np.ndarray,
    support_normal: np.ndarray,
    support_offset_m: float,
    local_support_height_m: float,
    target_clearance_m: float,
) -> tuple[np.ndarray, float, float]:
    """Lower a TCP until the complete front mesh reaches a clearance target.

    This is the counterpart to :func:`lift_tcp_for_front_mesh_clearance`.
    It removes unused support-normal gap for both vertical and oblique grasps,
    while the following lift check remains the final lower-bound authority.
    """

    position = np.asarray(tcp, dtype=np.float64).reshape(-1)
    orientation = np.asarray(rotation, dtype=np.float64)
    vertices = np.asarray(front_mesh_vertices, dtype=np.float64)
    normal = np.asarray(support_normal, dtype=np.float64).reshape(-1)
    if position.shape != (3,) or normal.shape != (3,):
        raise ValueError("TCP and support normal must contain three values")
    if orientation.shape != (3, 3):
        raise ValueError("finger orientation must be a 3x3 matrix")
    if vertices.ndim != 2 or vertices.shape[1] != 3 or not len(vertices):
        raise ValueError("front finger mesh must contain XYZ vertices")
    if not all(
        np.all(np.isfinite(value))
        for value in (position, orientation, vertices, normal)
    ):
        raise ValueError("front-mesh clearance inputs must be finite")
    normal_norm = float(np.linalg.norm(normal))
    if normal_norm < 1e-9:
        raise ValueError("support normal must be non-zero")
    normal /= normal_norm
    mesh_world = vertices @ orientation.T + position
    minimum_height = float(
        np.min(mesh_world @ normal + float(support_offset_m))
    )
    desired_height = float(local_support_height_m) + float(target_clearance_m)
    lowering_m = max(0.0, minimum_height - desired_height)
    return position - normal * lowering_m, lowering_m, minimum_height
