"""Small dependency-free serial-chain FK/IK for Isaac control clients.

The model is read from the canonical WIT_description URDF.  Isaac Sim still
uses the USD for physics; this module avoids copying robot geometry or requiring
Pinocchio inside Isaac's Python runtime.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np


def _vector(text: str | None, default: tuple[float, float, float]) -> np.ndarray:
    return np.asarray(default if not text else [float(value) for value in text.split()])


def _rotation_rpy(rpy: np.ndarray) -> np.ndarray:
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.asarray(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def _axis_angle(axis: np.ndarray, angle: float) -> np.ndarray:
    axis = axis / np.linalg.norm(axis)
    x, y, z = axis
    c, s, one_c = math.cos(angle), math.sin(angle), 1.0 - math.cos(angle)
    return np.asarray(
        [
            [c + x*x*one_c, x*y*one_c - z*s, x*z*one_c + y*s],
            [y*x*one_c + z*s, c + y*y*one_c, y*z*one_c - x*s],
            [z*x*one_c - y*s, z*y*one_c + x*s, c + z*z*one_c],
        ]
    )


def _transform(rotation: np.ndarray | None = None, translation: np.ndarray | None = None) -> np.ndarray:
    result = np.eye(4)
    if rotation is not None:
        result[:3, :3] = rotation
    if translation is not None:
        result[:3, 3] = translation
    return result


@dataclass(frozen=True)
class Joint:
    name: str
    kind: str
    parent: str
    child: str
    origin: np.ndarray
    axis: np.ndarray
    lower: float
    upper: float


@dataclass(frozen=True)
class IKResult:
    positions: np.ndarray
    success: bool
    error: float
    iterations: int


class SerialKinematics:
    def __init__(self, urdf_path: Path, joint_names: tuple[str, ...], end_frame: str) -> None:
        root = ET.parse(urdf_path).getroot()
        by_child: dict[str, Joint] = {}
        by_name: dict[str, Joint] = {}
        for element in root.findall("joint"):
            origin = element.find("origin")
            xyz = _vector(None if origin is None else origin.get("xyz"), (0.0, 0.0, 0.0))
            rpy = _vector(None if origin is None else origin.get("rpy"), (0.0, 0.0, 0.0))
            axis_element = element.find("axis")
            axis = _vector(None if axis_element is None else axis_element.get("xyz"), (1.0, 0.0, 0.0))
            limit = element.find("limit")
            lower = -math.inf if limit is None or limit.get("lower") is None else float(limit.get("lower"))
            upper = math.inf if limit is None or limit.get("upper") is None else float(limit.get("upper"))
            joint = Joint(
                name=str(element.get("name")),
                kind=str(element.get("type")),
                parent=str(element.find("parent").get("link")),
                child=str(element.find("child").get("link")),
                origin=_transform(_rotation_rpy(rpy), xyz),
                axis=axis,
                lower=lower,
                upper=upper,
            )
            by_child[joint.child] = joint
            by_name[joint.name] = joint

        chain: list[Joint] = []
        link = end_frame
        while link in by_child:
            joint = by_child[link]
            chain.append(joint)
            link = joint.parent
        chain.reverse()
        active = tuple(joint.name for joint in chain if joint.kind != "fixed")
        if active != joint_names:
            raise ValueError(f"URDF arm chain {active} does not match configured joints {joint_names}")
        self.chain = tuple(chain)
        self.joint_names = joint_names
        selected = [by_name[name] for name in joint_names]
        self.lower = np.asarray([joint.lower for joint in selected])
        self.upper = np.asarray([joint.upper for joint in selected])

    def forward(self, positions: np.ndarray) -> np.ndarray:
        transform = np.eye(4)
        active_index = 0
        for joint in self.chain:
            transform = transform @ joint.origin
            if joint.kind in {"revolute", "continuous"}:
                transform = transform @ _transform(_axis_angle(joint.axis, float(positions[active_index])))
                active_index += 1
            elif joint.kind == "prismatic":
                transform = transform @ _transform(translation=joint.axis * float(positions[active_index]))
                active_index += 1
        return transform

    def jacobian(self, positions: np.ndarray) -> np.ndarray:
        transform = np.eye(4)
        columns: list[tuple[str, np.ndarray, np.ndarray]] = []
        active_index = 0
        for joint in self.chain:
            transform = transform @ joint.origin
            if joint.kind != "fixed":
                columns.append((joint.kind, transform[:3, :3] @ joint.axis, transform[:3, 3].copy()))
                if joint.kind in {"revolute", "continuous"}:
                    transform = transform @ _transform(_axis_angle(joint.axis, float(positions[active_index])))
                elif joint.kind == "prismatic":
                    transform = transform @ _transform(translation=joint.axis * float(positions[active_index]))
                active_index += 1
        end = transform[:3, 3]
        result = np.zeros((6, len(columns)))
        for index, (kind, axis, origin) in enumerate(columns):
            if kind in {"revolute", "continuous"}:
                result[:3, index] = np.cross(axis, end - origin)
                result[3:, index] = axis
            else:
                result[:3, index] = axis
        return result

    def inverse(
        self,
        target: np.ndarray,
        seed: np.ndarray,
        *,
        position_only: bool = False,
        tolerance: float = 1e-4,
        max_iterations: int = 500,
    ) -> IKResult:
        q = np.clip(np.asarray(seed, dtype=float).copy(), self.lower, self.upper)
        damping = 1e-4
        for iteration in range(max_iterations + 1):
            current = self.forward(q)
            position_error = target[:3, 3] - current[:3, 3]
            if position_only:
                error = position_error
                jacobian = self.jacobian(q)[:3]
            else:
                rotation_error = 0.5 * sum(
                    np.cross(current[:3, i], target[:3, i]) for i in range(3)
                )
                error = np.concatenate((position_error, rotation_error))
                jacobian = self.jacobian(q)
            norm = float(np.linalg.norm(error))
            if norm <= tolerance:
                return IKResult(q, True, norm, iteration)
            system = jacobian @ jacobian.T + damping * np.eye(jacobian.shape[0])
            step = jacobian.T @ np.linalg.solve(system, error)
            q = np.clip(q + np.clip(step, -0.15, 0.15), self.lower, self.upper)
        return IKResult(q, False, norm, max_iterations)


def pose_from_xyz_rpy(xyz: np.ndarray, rpy: np.ndarray) -> np.ndarray:
    return _transform(_rotation_rpy(np.asarray(rpy, dtype=float)), np.asarray(xyz, dtype=float))
