"""Depth-camera geometry with explicit frame and metre conventions."""

from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
import struct

import numpy as np
import cv2
from scipy.spatial import cKDTree


@dataclass(frozen=True)
class SupportPlane:
    """A plane whose positive normal points from the support toward the target."""

    normal: np.ndarray
    offset: float
    inlier_count: int
    rmse_m: float
    target_height_m: float
    support_depth_delta_m: float

    def signed_distance(self, points: np.ndarray) -> np.ndarray:
        return np.asarray(points, dtype=np.float64) @ self.normal + self.offset


@lru_cache(maxsize=8)
def load_stl_vertices(path_value: str) -> np.ndarray:
    """Load STL triangle vertices in metres without adding a mesh dependency."""

    path = Path(path_value).expanduser().resolve()
    raw = path.read_bytes()
    vertices: np.ndarray
    if len(raw) >= 84:
        triangle_count = struct.unpack_from("<I", raw, 80)[0]
        if 84 + triangle_count * 50 == len(raw):
            dtype = np.dtype(
                [
                    ("normal", "<f4", 3),
                    ("vertices", "<f4", (3, 3)),
                    ("attribute", "<u2"),
                ]
            )
            triangles = np.frombuffer(
                raw, dtype=dtype, offset=84, count=triangle_count
            )
            vertices = triangles["vertices"].reshape(-1, 3)
        else:
            vertices = np.empty((0, 3), dtype=np.float32)
    else:
        vertices = np.empty((0, 3), dtype=np.float32)
    if not len(vertices):
        parsed = []
        for line in raw.decode("ascii", errors="ignore").splitlines():
            fields = line.strip().split()
            if fields[:1] == ["vertex"] and len(fields) == 4:
                parsed.append([float(value) for value in fields[1:]])
        vertices = np.asarray(parsed, dtype=np.float32)
    if vertices.ndim != 2 or vertices.shape[1] != 3 or not len(vertices):
        raise ValueError(f"STL contains no triangle vertices: {path}")
    if not np.isfinite(vertices).all():
        raise ValueError(f"STL contains non-finite vertices: {path}")
    vertices.setflags(write=False)
    return vertices


def adjust_grasp_depths_for_tcp_mesh(
    grasps: np.ndarray,
    plane: SupportPlane,
    left_finger_vertices: np.ndarray,
    right_finger_vertices: np.ndarray,
    base_vertices: np.ndarray | None,
    tip_length_m: float,
    minimum_clearance_m: float,
    minimum_insertion_m: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Limit GraspNet insertion using the real fingertip-TCP gripper meshes.

    GraspNet's translation is the target seed and its depth advances the tip
    plane along local +X. The WIT TCP is the centre of that physical tip plane.
    """

    values = np.asarray(grasps, dtype=np.float64)
    if values.ndim != 2 or values.shape[1] != 17:
        raise ValueError("grasps must have shape (N, 17)")
    fingers = [
        np.asarray(left_finger_vertices, dtype=np.float64),
        np.asarray(right_finger_vertices, dtype=np.float64),
    ]
    if any(
        mesh.ndim != 2 or mesh.shape[1] != 3 or not len(mesh)
        for mesh in fingers
    ):
        raise ValueError("each finger mesh must contain XYZ vertices")
    if tip_length_m <= 0.0:
        raise ValueError("tip length must be positive")
    fingers = [mesh[mesh[:, 0] >= -float(tip_length_m)] for mesh in fingers]
    if any(not len(mesh) for mesh in fingers):
        raise ValueError("tip length selected no finger mesh vertices")
    base = None
    if base_vertices is not None:
        base = np.asarray(base_vertices, dtype=np.float64)
        if base.ndim != 2 or base.shape[1] != 3 or not len(base):
            raise ValueError("base mesh must contain XYZ vertices")
    if minimum_insertion_m < 0.0:
        raise ValueError("minimum insertion must be non-negative")

    adjusted = values.copy()
    requested_depths = values[:, 3].copy()
    keep = np.ones(len(values), dtype=bool)
    clearances = np.empty(len(values), dtype=np.float64)
    for index, row in enumerate(values):
        width = float(row[1])
        rotation = row[4:13].reshape(3, 3)
        approach = rotation[:, 0]
        left = fingers[0].copy()
        right = fingers[1].copy()
        left[:, 1] += width * 0.5
        right[:, 1] -= width * 0.5
        mesh_parts = [left, right]
        if base is not None:
            mesh_parts.append(base)
        physical_mesh = np.vstack(mesh_parts)
        at_zero = physical_mesh @ rotation.T + row[13:16]
        zero_clearance = float(np.min(plane.signed_distance(at_zero)))
        clearance_rate = float(plane.normal @ approach)
        requested = max(0.0, float(row[3]))
        maximum_safe = requested
        if clearance_rate < -1e-9:
            maximum_safe = min(
                requested,
                (zero_clearance - float(minimum_clearance_m)) / -clearance_rate,
            )
        elif zero_clearance < float(minimum_clearance_m):
            maximum_safe = -np.inf
        insertion = max(0.0, maximum_safe) if np.isfinite(maximum_safe) else 0.0
        adjusted[index, 3] = insertion
        tcp = row[13:16] + insertion * approach
        placed = physical_mesh @ rotation.T + tcp
        clearances[index] = float(np.min(plane.signed_distance(placed)))
        keep[index] = (
            insertion >= float(minimum_insertion_m)
            and clearances[index] >= float(minimum_clearance_m) - 1e-9
        )
    return adjusted, keep, clearances, requested_depths


def scale_intrinsics(
    intrinsic: np.ndarray,
    source_size: tuple[int, int],
    target_size: tuple[int, int],
) -> np.ndarray:
    """Scale K from source (width, height) to target without crop offsets."""

    matrix = np.asarray(intrinsic, dtype=np.float64)
    if matrix.shape != (3, 3):
        raise ValueError("intrinsic must be a 3x3 matrix")
    source_width, source_height = source_size
    target_width, target_height = target_size
    if min(source_width, source_height, target_width, target_height) <= 0:
        raise ValueError("image dimensions must be positive")
    result = matrix.copy()
    result[0, :] *= target_width / source_width
    result[1, :] *= target_height / source_height
    result[2, :] = (0.0, 0.0, 1.0)
    return result


def deproject_depth(
    depth_mm: np.ndarray,
    intrinsic: np.ndarray,
    minimum_m: float,
    maximum_m: float,
    workspace_min_m: np.ndarray | None = None,
    workspace_max_m: np.ndarray | None = None,
) -> np.ndarray:
    """Return valid XYZ points in depth_optical_frame, in metres."""

    depth = np.asarray(depth_mm, dtype=np.float32)
    matrix = np.asarray(intrinsic, dtype=np.float64)
    if depth.ndim != 2 or matrix.shape != (3, 3):
        raise ValueError("depth must be HxW and intrinsic must be 3x3")
    if not 0.0 <= minimum_m < maximum_m:
        raise ValueError("invalid depth range")

    z = depth / 1000.0
    rows, columns = np.indices(depth.shape, dtype=np.float32)
    x = (columns - matrix[0, 2]) * z / matrix[0, 0]
    y = (rows - matrix[1, 2]) * z / matrix[1, 1]
    points = np.stack((x, y, z), axis=-1)
    mask = np.isfinite(points).all(axis=-1) & (z >= minimum_m) & (z <= maximum_m)
    if workspace_min_m is not None and workspace_max_m is not None:
        lower = np.asarray(workspace_min_m, dtype=np.float64).reshape(3)
        upper = np.asarray(workspace_max_m, dtype=np.float64).reshape(3)
        if np.any(lower >= upper):
            raise ValueError("workspace minimum must be below maximum")
        mask &= np.all((points >= lower) & (points <= upper), axis=-1)
    return points[mask].astype(np.float32, copy=False)


def deproject_depth_through_color_mask(
    depth_mm: np.ndarray,
    depth_intrinsic: np.ndarray,
    color_intrinsic: np.ndarray,
    color_distortion: np.ndarray,
    color_from_depth: np.ndarray,
    color_mask: np.ndarray,
    minimum_m: float,
    maximum_m: float,
    workspace_min_m: np.ndarray | None = None,
    workspace_max_m: np.ndarray | None = None,
) -> np.ndarray:
    """Return depth-frame XYZ points whose color projection falls in a mask.

    Depth values are deprojected in ``depth_optical_frame``. The factory
    ``color_from_depth`` transform and the active-resolution color calibration
    are then used to project every point into the (distorted) color image.
    Returned points remain in the depth frame so GraspNet and collision
    checking use one consistent coordinate system.
    """

    depth = np.asarray(depth_mm, dtype=np.float32)
    depth_k = np.asarray(depth_intrinsic, dtype=np.float64)
    color_k = np.asarray(color_intrinsic, dtype=np.float64)
    color_d = np.asarray(color_distortion, dtype=np.float64).reshape(-1)
    transform = np.asarray(color_from_depth, dtype=np.float64)
    mask_image = np.asarray(color_mask, dtype=bool)
    if depth.ndim != 2 or mask_image.ndim != 2:
        raise ValueError("depth and color mask must both be 2-D")
    if depth_k.shape != (3, 3) or color_k.shape != (3, 3):
        raise ValueError("depth and color intrinsics must be 3x3")
    if transform.shape != (4, 4):
        raise ValueError("color_from_depth must be 4x4")
    if not 0.0 <= minimum_m < maximum_m:
        raise ValueError("invalid depth range")

    z = depth / 1000.0
    rows, columns = np.indices(depth.shape, dtype=np.float32)
    x = (columns - depth_k[0, 2]) * z / depth_k[0, 0]
    y = (rows - depth_k[1, 2]) * z / depth_k[1, 1]
    points_image = np.stack((x, y, z), axis=-1)
    valid = (
        np.isfinite(points_image).all(axis=-1)
        & (z >= minimum_m)
        & (z <= maximum_m)
    )
    if workspace_min_m is not None and workspace_max_m is not None:
        lower = np.asarray(workspace_min_m, dtype=np.float64).reshape(3)
        upper = np.asarray(workspace_max_m, dtype=np.float64).reshape(3)
        if np.any(lower >= upper):
            raise ValueError("workspace minimum must be below maximum")
        valid &= np.all((points_image >= lower) & (points_image <= upper), axis=-1)

    points_depth = points_image[valid].astype(np.float64, copy=False)
    if len(points_depth) == 0:
        return np.empty((0, 3), dtype=np.float32)
    points_color = points_depth @ transform[:3, :3].T + transform[:3, 3]
    in_front = points_color[:, 2] > 0.0
    projected, _ = cv2.projectPoints(
        points_color,
        np.zeros(3, dtype=np.float64),
        np.zeros(3, dtype=np.float64),
        color_k,
        color_d,
    )
    pixels = np.rint(projected.reshape(-1, 2)).astype(np.int64)
    height, width = mask_image.shape
    inside = (
        in_front
        & (pixels[:, 0] >= 0)
        & (pixels[:, 0] < width)
        & (pixels[:, 1] >= 0)
        & (pixels[:, 1] < height)
    )
    selected = np.zeros(len(points_depth), dtype=bool)
    indices = np.flatnonzero(inside)
    selected[indices] = mask_image[pixels[indices, 1], pixels[indices, 0]]
    return points_depth[selected].astype(np.float32, copy=False)


def filter_foreground_depth_layer(
    points: np.ndarray,
    histogram_bin_m: float = 0.005,
    valley_ratio: float = 0.08,
    minimum_gap_bins: int = 3,
    minimum_layer_fraction: float = 0.25,
    minimum_second_peak_fraction: float = 0.05,
    cutoff_padding_m: float = 0.005,
) -> tuple[np.ndarray, dict[str, float | int | bool | None]]:
    """Remove a farther surface accidentally selected by a color mask.

    RGB and depth sensors have a physical baseline, so at object boundaries the
    depth camera can see background that is occluded in the color image. This
    routine finds a sustained low-density valley after the nearest significant
    depth peak and keeps the foreground side. If no second significant layer is
    present, it leaves the cloud unchanged.
    """

    cloud = np.asarray(points, dtype=np.float32)
    if cloud.ndim != 2 or cloud.shape[1] != 3:
        raise ValueError("points must have shape (N, 3)")
    if len(cloud) == 0:
        return cloud.copy(), {
            "applied": False,
            "input_points": 0,
            "output_points": 0,
            "cutoff_m": None,
        }
    if histogram_bin_m <= 0.0 or not 0.0 < valley_ratio < 1.0:
        raise ValueError("invalid foreground depth filter parameters")
    if minimum_gap_bins < 1 or not 0.0 < minimum_layer_fraction < 1.0:
        raise ValueError("invalid foreground depth filter parameters")

    z = cloud[:, 2].astype(np.float64)
    lower = np.floor(z.min() / histogram_bin_m) * histogram_bin_m
    upper = np.ceil(z.max() / histogram_bin_m) * histogram_bin_m + histogram_bin_m
    edges = np.arange(lower, upper + histogram_bin_m * 0.5, histogram_bin_m)
    histogram, _ = np.histogram(z, bins=edges)
    peak_count = int(histogram.max(initial=0))
    # A real surface commonly straddles two adjacent histogram bins.  Requiring
    # one *individual* far bin to contain the configured fraction misses that
    # surface when its combined population is large enough but each half is
    # just below the threshold.  Use a per-bin threshold only to locate a real
    # peak, then apply minimum_second_peak_fraction to the complete layer after
    # the separating valley.
    peak_threshold = max(12, int(np.ceil(peak_count * 0.12)))
    significant_bins = np.flatnonzero(histogram >= peak_threshold)
    if not len(significant_bins):
        return cloud.copy(), {
            "applied": False,
            "input_points": len(cloud),
            "output_points": len(cloud),
            "cutoff_m": None,
            "second_layer_points": 0,
        }

    first_peak = int(significant_bins[0])
    valley_limit = max(5, int(np.ceil(histogram[first_peak] * valley_ratio)))
    cumulative = np.cumsum(histogram)
    cutoff = None
    second_layer_points = 0
    minimum_second_layer_points = int(
        np.ceil(len(cloud) * minimum_second_peak_fraction)
    )
    for start in range(first_peak + 1, len(histogram) - minimum_gap_bins):
        stop = start + minimum_gap_bins
        before_fraction = cumulative[start - 1] / len(cloud)
        low_run = np.all(histogram[start:stop] <= valley_limit)
        far_histogram = histogram[stop:]
        far_count = int(np.sum(far_histogram))
        second_layer = (
            far_count >= minimum_second_layer_points
            and np.any(far_histogram >= peak_threshold)
        )
        if before_fraction >= minimum_layer_fraction and low_run and second_layer:
            cutoff = float(edges[start] + cutoff_padding_m)
            second_layer_points = far_count
            break

    if cutoff is None:
        filtered = cloud.copy()
        applied = False
    else:
        filtered = cloud[z <= cutoff].copy()
        applied = len(filtered) < len(cloud)
    return filtered, {
        "applied": applied,
        "input_points": len(cloud),
        "output_points": len(filtered),
        "cutoff_m": cutoff,
        "histogram_bin_m": float(histogram_bin_m),
        "second_layer_points": second_layer_points,
    }


def crop_local_context(
    scene_points: np.ndarray,
    target_points: np.ndarray,
    radius_m: float,
) -> tuple[np.ndarray, np.ndarray]:
    """Crop a spherical scene neighborhood around the robust target center."""

    scene = np.asarray(scene_points, dtype=np.float32)
    target = np.asarray(target_points, dtype=np.float32)
    if scene.ndim != 2 or scene.shape[1] != 3 or target.ndim != 2 or target.shape[1] != 3:
        raise ValueError("scene and target points must have shape (N, 3)")
    if len(scene) == 0 or len(target) == 0 or radius_m <= 0.0:
        raise ValueError("local context requires non-empty clouds and a positive radius")
    center = np.median(target, axis=0)
    keep = np.linalg.norm(scene - center, axis=1) <= float(radius_m)
    return scene[keep].copy(), center.astype(np.float32)


def remove_statistical_outliers(
    points: np.ndarray,
    neighbor_count: int = 20,
    standard_deviation_ratio: float = 2.0,
) -> tuple[np.ndarray, int]:
    """Remove sparse points using mean k-nearest-neighbor distance."""

    cloud = np.asarray(points, dtype=np.float32)
    if cloud.ndim != 2 or cloud.shape[1] != 3:
        raise ValueError("points must have shape (N, 3)")
    if len(cloud) < 3:
        return cloud.copy(), 0
    neighbors = min(max(2, int(neighbor_count) + 1), len(cloud))
    distances, _ = cKDTree(cloud).query(cloud, k=neighbors, workers=-1)
    mean_distance = np.mean(distances[:, 1:], axis=1)
    threshold = float(mean_distance.mean()) + float(standard_deviation_ratio) * float(
        mean_distance.std()
    )
    keep = mean_distance <= threshold
    return cloud[keep].copy(), int(np.count_nonzero(~keep))


def split_target_environment(
    scene_points: np.ndarray,
    target_points: np.ndarray,
    target_exclusion_distance_m: float = 0.004,
) -> np.ndarray:
    """Remove points belonging to the segmented target from a scene cloud."""

    scene = np.asarray(scene_points, dtype=np.float32)
    target = np.asarray(target_points, dtype=np.float32)
    if scene.ndim != 2 or scene.shape[1] != 3 or len(scene) == 0:
        raise ValueError("scene points must have shape (N, 3) and be non-empty")
    if target.ndim != 2 or target.shape[1] != 3 or len(target) == 0:
        raise ValueError("target points must have shape (N, 3) and be non-empty")
    if target_exclusion_distance_m <= 0.0:
        raise ValueError("target exclusion distance must be positive")
    distances, _ = cKDTree(target).query(scene, k=1, workers=-1)
    return scene[distances > float(target_exclusion_distance_m)].copy()


def fit_support_plane(
    environment_points: np.ndarray,
    target_points: np.ndarray,
    search_radius_m: float = 0.15,
    distance_threshold_m: float = 0.004,
    iterations: int = 400,
    minimum_inliers: int = 200,
    minimum_target_height_m: float = 0.003,
    maximum_target_height_m: float = 0.15,
    minimum_support_depth_delta_m: float = 0.003,
    maximum_support_depth_delta_m: float = 0.15,
    depth_preference_scale_m: float = 0.03,
    seed: int = 0,
) -> SupportPlane:
    """Fit the dominant nearby support plane with deterministic RANSAC."""

    environment = np.asarray(environment_points, dtype=np.float64)
    target = np.asarray(target_points, dtype=np.float64)
    if environment.ndim != 2 or environment.shape[1] != 3 or len(environment) < 3:
        raise ValueError("environment points must contain at least three XYZ points")
    if target.ndim != 2 or target.shape[1] != 3 or len(target) == 0:
        raise ValueError("target points must have shape (N, 3) and be non-empty")
    if search_radius_m <= 0.0 or distance_threshold_m <= 0.0:
        raise ValueError("support-plane radii and thresholds must be positive")
    center = np.median(target, axis=0)
    local = environment[
        np.linalg.norm(environment - center, axis=1) <= float(search_radius_m)
    ]
    if len(local) < minimum_inliers:
        raise RuntimeError(
            f"support-plane neighborhood has only {len(local)} points; "
            f"need {minimum_inliers}"
        )

    generator = np.random.default_rng(seed)
    best_mask = None
    best_count = 0
    best_score = -np.inf
    for _ in range(int(iterations)):
        sample = local[generator.choice(len(local), 3, replace=False)]
        normal = np.cross(sample[1] - sample[0], sample[2] - sample[0])
        norm = float(np.linalg.norm(normal))
        if norm < 1e-9:
            continue
        normal /= norm
        offset = -float(normal @ sample[0])
        if abs(normal[2]) < 0.2:
            continue
        plane_depth = -float(
            normal[0] * center[0] + normal[1] * center[1] + offset
        ) / float(normal[2])
        support_depth_delta = plane_depth - float(center[2])
        if not (
            minimum_support_depth_delta_m
            <= support_depth_delta
            <= maximum_support_depth_delta_m
        ):
            continue
        target_height = float(np.median(target @ normal + offset))
        if target_height < 0.0:
            normal = -normal
            offset = -offset
            target_height = -target_height
        if not minimum_target_height_m <= target_height <= maximum_target_height_m:
            continue
        mask = np.abs(local @ normal + offset) <= float(distance_threshold_m)
        count = int(np.count_nonzero(mask))
        score = count * np.exp(
            -support_depth_delta / max(float(depth_preference_scale_m), 1e-6)
        )
        if count >= minimum_inliers and score > best_score:
            best_count = count
            best_score = score
            best_mask = mask

    if best_mask is None or best_count < minimum_inliers:
        raise RuntimeError(
            f"support plane not found: best inliers {best_count}/{minimum_inliers}"
        )
    inliers = local[best_mask]
    centroid = inliers.mean(axis=0)
    _, _, right_vectors = np.linalg.svd(inliers - centroid, full_matrices=False)
    normal = right_vectors[-1]
    offset = -float(normal @ centroid)
    if abs(normal[2]) < 0.2:
        raise RuntimeError("refined support plane is nearly parallel to the view ray")
    plane_depth = -float(
        normal[0] * center[0] + normal[1] * center[1] + offset
    ) / float(normal[2])
    support_depth_delta = plane_depth - float(center[2])
    if not (
        minimum_support_depth_delta_m
        <= support_depth_delta
        <= maximum_support_depth_delta_m
    ):
        raise RuntimeError(
            f"refined support depth delta {support_depth_delta:.4f} m is invalid"
        )
    target_height = float(np.median(target @ normal + offset))
    if target_height < 0.0:
        normal = -normal
        offset = -offset
        target_height = -target_height
    residuals = inliers @ normal + offset
    return SupportPlane(
        normal=np.asarray(normal, dtype=np.float64),
        offset=offset,
        inlier_count=len(inliers),
        rmse_m=float(np.sqrt(np.mean(residuals * residuals))),
        target_height_m=target_height,
        support_depth_delta_m=support_depth_delta,
    )


def support_grasp_metrics(
    grasps: np.ndarray,
    plane: SupportPlane,
    maximum_approach_angle_deg: float,
    minimum_clearance_m: float,
    finger_length_m: float,
    finger_height_m: float,
    finger_width_m: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Evaluate top-down direction and physical finger clearance per grasp."""

    values = np.asarray(grasps, dtype=np.float64)
    if values.ndim != 2 or values.shape[1] != 17:
        raise ValueError("grasps must have shape (N, 17)")
    if len(values) == 0:
        empty = np.empty(0, dtype=np.float64)
        return np.empty(0, dtype=bool), empty, empty
    rotations = values[:, 4:13].reshape(-1, 3, 3)
    approach = rotations[:, :, 0]
    desired = -np.asarray(plane.normal, dtype=np.float64)
    cosine = np.clip(approach @ desired, -1.0, 1.0)
    angles_deg = np.rad2deg(np.arccos(cosine))

    minimum_clearances = np.empty(len(values), dtype=np.float64)
    for index, (row, rotation) in enumerate(zip(values, rotations)):
        width = float(row[1])
        depth = float(row[3])
        local_corners = np.array(
            [
                [x, y, z]
                for x in (depth - finger_length_m, depth)
                for y in (-(width * 0.5 + finger_width_m), width * 0.5 + finger_width_m)
                for z in (-finger_height_m * 0.5, finger_height_m * 0.5)
            ],
            dtype=np.float64,
        )
        world_corners = local_corners @ rotation.T + row[13:16]
        minimum_clearances[index] = float(
            np.min(plane.signed_distance(world_corners))
        )
    keep = (angles_deg <= float(maximum_approach_angle_deg)) & (
        minimum_clearances >= float(minimum_clearance_m)
    )
    return keep, angles_deg, minimum_clearances


def semantic_grasp_occupancy(
    grasps: np.ndarray,
    target_points: np.ndarray,
    environment_points: np.ndarray,
    finger_length_m: float,
    minimum_target_points: int,
    maximum_environment_points: int,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Require target, and reject foreign geometry, between the two fingers."""

    values = np.asarray(grasps, dtype=np.float64)
    target = np.asarray(target_points, dtype=np.float64)
    environment = np.asarray(environment_points, dtype=np.float64)
    if values.ndim != 2 or values.shape[1] != 17:
        raise ValueError("grasps must have shape (N, 17)")
    target_counts = np.zeros(len(values), dtype=np.int64)
    environment_counts = np.zeros(len(values), dtype=np.int64)
    for index, row in enumerate(values):
        rotation = row[4:13].reshape(3, 3)
        width, height, depth = float(row[1]), float(row[2]), float(row[3])
        for cloud, output in (
            (target, target_counts),
            (environment, environment_counts),
        ):
            local = (cloud - row[13:16]) @ rotation
            inside = (
                (local[:, 0] >= depth - finger_length_m)
                & (local[:, 0] <= depth)
                & (np.abs(local[:, 1]) <= width * 0.5)
                & (np.abs(local[:, 2]) <= height * 0.5)
            )
            output[index] = int(np.count_nonzero(inside))
    keep = (target_counts >= int(minimum_target_points)) & (
        environment_counts <= int(maximum_environment_points)
    )
    return keep, target_counts, environment_counts


def filter_environment_above_support(
    environment_points: np.ndarray,
    plane: SupportPlane,
    minimum_height_m: float,
) -> tuple[np.ndarray, int]:
    """Remove support-band points while retaining raised walls and obstacles."""

    environment = np.asarray(environment_points, dtype=np.float32)
    if environment.ndim != 2 or environment.shape[1] != 3:
        raise ValueError("environment points must have shape (N, 3)")
    if minimum_height_m < 0.0:
        raise ValueError("minimum support obstacle height must be non-negative")
    keep = plane.signed_distance(environment) > float(minimum_height_m)
    return environment[keep].copy(), int(np.count_nonzero(~keep))


def filter_grasps_by_target_distance(
    grasps: np.ndarray,
    target_points: np.ndarray,
    maximum_distance_m: float,
) -> tuple[np.ndarray, np.ndarray]:
    """Keep grasps whose translation lies near the segmented target surface."""

    values = np.asarray(grasps, dtype=np.float64)
    target = np.asarray(target_points, dtype=np.float32)
    if values.ndim != 2 or values.shape[1] != 17:
        raise ValueError("grasps must have shape (N, 17)")
    if target.ndim != 2 or target.shape[1] != 3 or len(target) == 0:
        raise ValueError("target points must have shape (N, 3) and be non-empty")
    if maximum_distance_m <= 0.0:
        raise ValueError("maximum grasp-to-target distance must be positive")
    if len(values) == 0:
        return values.copy(), np.empty(0, dtype=np.float64)
    distances, _ = cKDTree(target).query(values[:, 13:16], k=1, workers=-1)
    keep = distances <= float(maximum_distance_m)
    return values[keep].copy(), np.asarray(distances, dtype=np.float64)


def sample_points(points: np.ndarray, count: int, seed: int = 0) -> np.ndarray:
    """Sample exactly count points, repeating only when the cloud is smaller."""

    cloud = np.asarray(points, dtype=np.float32)
    if cloud.ndim != 2 or cloud.shape[1] != 3 or len(cloud) == 0:
        raise ValueError("point cloud must contain at least one XYZ point")
    if count <= 0:
        raise ValueError("count must be positive")
    generator = np.random.default_rng(seed)
    indices = generator.choice(len(cloud), count, replace=len(cloud) < count)
    return cloud[indices]


def sample_target_weighted_context(
    context_points: np.ndarray,
    target_points: np.ndarray,
    count: int,
    target_fraction: float,
    seed: int = 0,
) -> np.ndarray:
    """Sample local geometry while guaranteeing target representation.

    A small object on a table can contribute only a few percent of a local
    scene crop. Explicit target sampling prevents the support surface from
    dominating GraspNet while the context still describes nearby collisions.
    """

    context = np.asarray(context_points, dtype=np.float32)
    target = np.asarray(target_points, dtype=np.float32)
    if context.ndim != 2 or context.shape[1] != 3 or len(context) == 0:
        raise ValueError("context points must have shape (N, 3) and be non-empty")
    if target.ndim != 2 or target.shape[1] != 3 or len(target) == 0:
        raise ValueError("target points must have shape (N, 3) and be non-empty")
    if count <= 0 or not 0.0 <= target_fraction <= 1.0:
        raise ValueError("invalid sample count or target fraction")
    target_count = int(round(count * target_fraction))
    context_count = count - target_count
    parts = []
    if context_count:
        parts.append(sample_points(context, context_count, seed))
    if target_count:
        parts.append(sample_points(target, target_count, seed + 1))
    sampled = np.concatenate(parts, axis=0)
    return sampled[np.random.default_rng(seed + 2).permutation(len(sampled))]


def transform_grasp_array(grasps: np.ndarray, target_from_source: np.ndarray) -> np.ndarray:
    """Transform GraspNet's Nx17 array into a target optical frame."""

    values = np.asarray(grasps, dtype=np.float64)
    transform = np.asarray(target_from_source, dtype=np.float64)
    if values.ndim != 2 or values.shape[1] != 17:
        raise ValueError("grasps must have shape (N, 17)")
    if transform.shape != (4, 4):
        raise ValueError("transform must have shape (4, 4)")
    result = values.copy()
    rotation = transform[:3, :3]
    translation = transform[:3, 3]
    source_rotation = result[:, 4:13].reshape(-1, 3, 3)
    result[:, 4:13] = np.einsum("ij,njk->nik", rotation, source_rotation).reshape(-1, 9)
    result[:, 13:16] = result[:, 13:16] @ rotation.T + translation
    return result

