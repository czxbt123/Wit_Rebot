"""Headless GraspNet Baseline runtime; this module never commands the robot."""

from __future__ import annotations

import sys
from pathlib import Path
from typing import Any

import numpy as np
import torch


class GraspNetRuntime:
    def __init__(
        self,
        baseline_root: Path,
        checkpoint: Path,
        num_view: int = 300,
        device: str = "cuda:0",
    ) -> None:
        for child in ("models", "dataset", "utils", "pointnet2"):
            path = str(baseline_root / child)
            if path not in sys.path:
                sys.path.insert(0, path)

        from graspnet import GraspNet, pred_decode
        from collision_detector import ModelFreeCollisionDetector
        from graspnetAPI import GraspGroup

        if device.startswith("cuda") and not torch.cuda.is_available():
            raise RuntimeError("CUDA was requested but torch.cuda.is_available() is false")
        self.device = torch.device(device)
        self.pred_decode = pred_decode
        self.collision_detector_type = ModelFreeCollisionDetector
        self.grasp_group_type = GraspGroup
        self.net = GraspNet(
            input_feature_dim=0,
            num_view=num_view,
            num_angle=12,
            num_depth=4,
            cylinder_radius=0.05,
            hmin=-0.02,
            hmax_list=[0.01, 0.02, 0.03, 0.04],
            is_training=False,
        ).to(self.device)
        state = torch.load(checkpoint, map_location=self.device)
        self.net.load_state_dict(state["model_state_dict"])
        self.epoch = int(state.get("epoch", -1))
        self.net.eval()

    def infer(
        self,
        sampled_points: np.ndarray,
        full_cloud: np.ndarray,
        collision_threshold: float,
        voxel_size_m: float,
        approach_distance_m: float,
        minimum_score: float = 0.0,
    ) -> tuple[np.ndarray, dict[str, int]]:
        tensor = torch.from_numpy(
            np.asarray(sampled_points, dtype=np.float32)[None, ...]
        ).to(self.device)
        with torch.no_grad():
            result: dict[str, Any] = self.net({"point_clouds": tensor})
            decoded = self.pred_decode(result)[0].detach().cpu().numpy()
        grasps = self.grasp_group_type(decoded)
        raw_count = len(grasps)
        collision_count = 0
        if collision_threshold > 0.0 and raw_count:
            detector = self.collision_detector_type(full_cloud, voxel_size=voxel_size_m)
            collision = detector.detect(
                grasps,
                approach_dist=approach_distance_m,
                collision_thresh=collision_threshold,
            )
            collision_count = int(np.count_nonzero(collision))
            grasps = grasps[~collision]
        before_score = len(grasps)
        if minimum_score > 0.0 and before_score:
            grasps = grasps[np.asarray(grasps.scores) >= float(minimum_score)]
        score_removed = before_score - len(grasps)
        grasps.sort_by_score()
        return grasps.grasp_group_array.copy(), {
            "decoded": raw_count,
            "collision_removed": collision_count,
            "score_removed": score_removed,
            "remaining": len(grasps),
        }

    def non_maximum_suppression(
        self,
        grasp_array: np.ndarray,
        translation_threshold_m: float,
        rotation_threshold_deg: float,
    ) -> tuple[np.ndarray, int]:
        """Suppress spatially and rotationally redundant grasp candidates."""

        values = np.asarray(grasp_array, dtype=np.float64)
        if values.ndim != 2 or values.shape[1] != 17:
            raise ValueError("grasps must have shape (N, 17)")
        if len(values) == 0:
            return values.copy(), 0

        # graspnetAPI delegates NMS to the separately compiled ``grasp_nms``
        # package. Keep this deployment self-contained: decoded groups contain
        # only tens of candidates, so this small O(N^2) pass is inexpensive.
        values = values[np.argsort(values[:, 0])[::-1]]
        translation_threshold = float(translation_threshold_m)
        rotation_threshold = np.deg2rad(float(rotation_threshold_deg))
        # Parallel jaws are unchanged after a 180-degree turn around the grasp
        # approach axis, so include that symmetry in the rotation distance.
        jaw_symmetry = np.diag([1.0, -1.0, -1.0])
        kept: list[np.ndarray] = []
        for candidate in values:
            candidate_rotation = candidate[4:13].reshape(3, 3)
            candidate_translation = candidate[13:16]
            duplicate = False
            for accepted in kept:
                if (
                    np.linalg.norm(candidate_translation - accepted[13:16])
                    > translation_threshold
                ):
                    continue
                accepted_rotation = accepted[4:13].reshape(3, 3)
                relative = accepted_rotation.T @ candidate_rotation
                symmetric_relative = accepted_rotation.T @ (
                    candidate_rotation @ jaw_symmetry
                )
                cosine = np.clip((np.trace(relative) - 1.0) * 0.5, -1.0, 1.0)
                symmetric_cosine = np.clip(
                    (np.trace(symmetric_relative) - 1.0) * 0.5, -1.0, 1.0
                )
                angle = min(np.arccos(cosine), np.arccos(symmetric_cosine))
                if angle <= rotation_threshold:
                    duplicate = True
                    break
            if not duplicate:
                kept.append(candidate)

        result = np.asarray(kept, dtype=np.float64).reshape(-1, 17)
        return result, len(values) - len(result)

