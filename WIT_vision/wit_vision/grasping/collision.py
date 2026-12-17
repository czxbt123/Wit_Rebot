"""Wit_Rebot_HT self-collision and measured scene checks for grasp paths."""
from __future__ import annotations

import math
from pathlib import Path

import coal
import numpy as np
import pinocchio as pin
from wit_pinocchio.kinematics.robot_model import load_robot_geometry


def _finite_vector(value: object, size: int, name: str) -> np.ndarray:
    vector = np.asarray(value, dtype=np.float64)
    if vector.shape != (size,) or not np.all(np.isfinite(vector)):
        raise ValueError(f"{name} must contain {size} finite values")
    return vector


class CollisionSweep:
    """Sample the same straight joint paths used by the grasp console."""

    def __init__(self, urdf: Path, plan: dict, payload: dict, execution: dict,
                 opening_m: float):
        self.model = pin.buildModelFromUrdf(str(urdf))
        self.data = self.model.createData()
        self.geometry = load_robot_geometry(self.model, str(urdf), pin.GeometryType.COLLISION)
        self.vertices = {}
        self.fingers = {}
        for index, obj in enumerate(self.geometry.geometryObjects):
            name = self.model.frames[obj.parentFrame].name
            vertices = np.asarray(obj.geometry.vertices())
            self._store_vertices(index, vertices)
            if name in ("finger_left_link", "finger_right_link"):
                direction = 1.0 if name == "finger_left_link" else -1.0
                self.fingers[index] = (obj.placement.translation.copy(), direction)

        if payload.get("collision_boxes") and not self.model.existFrame(payload["frame"]):
            raise ValueError(f"tool payload frame is absent from the URDF: {payload['frame']}")
        for box in payload.get("collision_boxes", []):
            name = str(box["name"])
            dimensions, transform = self._box(box)
            frame_id = self.model.getFrameId(payload["frame"])
            frame = self.model.frames[frame_id]
            obj = pin.GeometryObject(
                name, frame.parentJoint, frame_id, frame.placement * transform,
                coal.Box(*dimensions),
            )
            index = self.geometry.addGeometryObject(obj)
            self._store_vertices(index, self._corners(-dimensions / 2, dimensions / 2))
        for i, first in enumerate(self.geometry.geometryObjects):
            for j in range(i + 1, self.geometry.ngeoms):
                second = self.geometry.geometryObjects[j]
                a, b = first.parentJoint, second.parentJoint
                if a != b and self.model.parents[a] != b and self.model.parents[b] != a:
                    self.geometry.addCollisionPair(pin.CollisionPair(i, j))
        if not self.geometry.collisionPairs:
            raise ValueError("active URDF has no usable robot self-collision pairs")
        self.reset_candidate(plan, execution, opening_m)

    def reset_candidate(self, plan: dict, execution: dict, opening_m: float):
        """Sequential reuse within a single robot/payload snapshot, never across threads."""
        self.geometry_data = pin.GeometryData(self.geometry)
        self.opening_m = opening_m
        self.minimum_support_clearance_m = float("inf")
        self.obstacles = []
        for box in execution.get("scene_boxes", []):
            dimensions, transform = self._box(box)
            self.obstacles.append((
                str(box["name"]),
                coal.CollisionObject(
                    coal.Box(*dimensions), coal.Transform3s(transform.rotation, transform.translation)
                ),
            ))
        self.plane = None
        if plane := plan.get("support_plane_base"):
            normal = _finite_vector(plane["normal"], 3, "support-plane normal")
            scale = np.linalg.norm(normal)
            offset = float(plane["offset_m"])
            radius = float(execution.get("support_check_radius_m", 0.15))
            if scale <= 1e-9 or not math.isfinite(offset) or not math.isfinite(radius) or radius <= 0:
                raise ValueError("invalid local support plane")
            grasp = next(item for item in plan["waypoints"] if item["name"] == "grasp")
            center = np.asarray(grasp["base_from_tcp"], dtype=np.float64)[:3, 3]
            clearance = float(execution.get("fingertip_clearance_m", -0.003))
            if not math.isfinite(clearance) or not -0.004 <= clearance <= 0.005:
                raise ValueError(
                    "fingertip clearance must be within [-0.004, 0.005] m"
                )
            self.plane = (normal / scale, offset / scale, center, radius, clearance)

    @staticmethod
    def _corners(lower: np.ndarray, upper: np.ndarray) -> np.ndarray:
        return np.asarray([[x, y, z] for x in (lower[0], upper[0])
                           for y in (lower[1], upper[1]) for z in (lower[2], upper[2])])

    def _store_vertices(self, index: int, vertices: np.ndarray) -> None:
        self.vertices[index] = (vertices, self._corners(vertices.min(0), vertices.max(0)))

    @staticmethod
    def _box(box: dict) -> tuple[np.ndarray, pin.SE3]:
        dimensions = _finite_vector(box["size_m"], 3, "collision box size_m")
        center = _finite_vector(box["center_m"], 3, "collision box center_m")
        rpy = _finite_vector(box.get("rpy_rad", [0, 0, 0]), 3, "collision box rpy_rad")
        if np.any(dimensions <= 0):
            raise ValueError("collision box dimensions must be positive")
        return dimensions, pin.SE3(pin.rpy.rpyToMatrix(rpy), center)

    def check(
        self,
        poses: list[np.ndarray],
        *,
        initial_penetration_tolerance_m: float = 0.0,
    ) -> int:
        """Check a sampled path, optionally allowing one shallow start contact.

        The tolerance applies only to the first path sample.  The immediately
        following sample and the rest of the path remain strict, so it can
        release a folded-home mesh boundary without masking a real collision.
        """
        tolerance = float(initial_penetration_tolerance_m)
        if not math.isfinite(tolerance) or not 0.0 <= tolerance <= 0.0005:
            raise ValueError(
                "initial penetration tolerance must be within [0, 0.0005] m"
            )
        samples = 0
        for segment_index, (start, stop) in enumerate(zip(poses, poses[1:])):
            # At most 0.01 rad between samples, including both endpoints.
            steps = max(1, math.ceil(float(np.max(np.abs(stop - start))) / 0.01))
            for sample_index, alpha in enumerate(np.linspace(0.0, 1.0, steps + 1)):
                q = start + alpha * (stop - start)
                # The closed pose checks every link. Only finger geometry moves
                # for the two subsequent openings at exactly the same q.
                for opening in (0.0, self.opening_m / 2, self.opening_m):
                    self._check_pose(
                        q,
                        opening,
                        fingers_only=opening != 0.0,
                        penetration_tolerance_m=(
                            tolerance
                            if segment_index == 0 and sample_index == 0
                            else 0.0
                        ),
                    )
                    samples += 1
        return samples

    def _check_pose(
        self,
        q: np.ndarray,
        opening: float,
        *,
        fingers_only: bool = False,
        penetration_tolerance_m: float = 0.0,
    ) -> None:
        # The runtime uses fixed closed fingers. Model both travel directions
        # in the collision sweep without adding any free dynamics coordinates.
        for index, (closed, direction) in self.fingers.items():
            placement = self.geometry.geometryObjects[index].placement
            placement.translation = closed + np.array([0.0, direction * opening / 2, 0.0])
        # When the one-sample escape tolerance is active, collect every
        # collision so a shallow mesh overlap cannot hide a deeper one.
        stop_at_first = penetration_tolerance_m <= 0.0
        if pin.computeCollisions(self.model, self.data, self.geometry,
                                 self.geometry_data, q, stop_at_first):
            for index, result in enumerate(self.geometry_data.collisionResults):
                if result.isCollision():
                    contacts = result.getContacts()
                    if (penetration_tolerance_m > 0.0 and contacts and
                            all(abs(float(contact.penetration_depth)) <=
                                penetration_tolerance_m for contact in contacts)):
                        continue
                    pair = self.geometry.collisionPairs[index]
                    first = self.geometry.geometryObjects[pair.first].name
                    second = self.geometry.geometryObjects[pair.second].name
                    raise RuntimeError(f"sampled robot self-collision: {first} with {second}")
        if self.plane is None and not self.obstacles:
            return
        indices = self.fingers if fingers_only else range(self.geometry.ngeoms)
        for index in indices:
            obj = self.geometry.geometryObjects[index]
            pose = self.geometry_data.oMg[index]
            if self.plane is not None:
                self._check_support(index, obj.name, pose)
            if self.obstacles:
                moving = coal.CollisionObject(
                    obj.geometry, coal.Transform3s(pose.rotation, pose.translation)
                )
                for name, obstacle in self.obstacles:
                    if coal.collide(moving, obstacle, coal.CollisionRequest(),
                                   coal.CollisionResult()):
                        raise RuntimeError(f"sampled scene collision: {obj.name} with {name}")

    def _check_support(self, index: int, name: str, pose: pin.SE3) -> None:
        normal, offset, center, radius, fingertip_clearance = self.plane
        vertices, bounds = self.vertices[index]
        corners = bounds @ pose.rotation.T + pose.translation
        # Reject penetration only near the fitted support. The plane fit does
        # not describe the entire bench or the ground under the robot base.
        relative = corners - center
        planar = relative - (relative @ normal)[:, None] * normal
        nearest = np.minimum(np.maximum(0.0, planar.min(0)), planar.max(0))
        clearance = fingertip_clearance if index in self.fingers else 0.0
        if nearest @ nearest > radius**2:
            return
        signed_height = vertices @ (pose.rotation.T @ normal) + (pose.translation @ normal + offset)
        minimum_height = float(np.min(signed_height))
        if index in self.fingers:
            self.minimum_support_clearance_m = min(
                self.minimum_support_clearance_m, minimum_height
            )
        if minimum_height < clearance:
            raise RuntimeError(
                f"sampled support collision: {name} has clearance "
                f"{1000.0 * minimum_height:.1f} mm"
            )
