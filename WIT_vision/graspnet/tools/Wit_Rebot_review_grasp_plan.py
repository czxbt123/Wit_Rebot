#!/usr/bin/env python3
"""Review only the GraspNet pose selected by the whole-robot path planner."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from graspnetAPI import GraspGroup
from Wit_Rebot_infer import (
    load_color_intrinsics,
    selected_camera_paths,
    show_preview,
)


def arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--result", type=Path, required=True)
    parser.add_argument("--plan", type=Path, required=True)
    parser.add_argument("--config", type=Path, required=True)
    return parser.parse_args()


def _row_from_pose(plan: dict, depth_from_color: np.ndarray) -> np.ndarray:
    candidate = plan["selected_candidate"]
    color_from_tcp = np.asarray(
        plan["selected_color_camera_from_tcp"], dtype=np.float64
    )
    depth_from_tcp = depth_from_color @ color_from_tcp
    insertion = float(candidate.get("depth_m", 0.0))
    # GraspGroup stores its reference point before the insertion distance.
    translation = (
        depth_from_tcp[:3, 3] - insertion * depth_from_tcp[:3, 0]
    )
    return np.concatenate(
        (
            [
                float(candidate["score"]),
                float(candidate["width_m"]),
                float(candidate["height_m"]),
                insertion,
            ],
            depth_from_tcp[:3, :3].reshape(-1),
            translation,
            [float(candidate.get("object_id", -1))],
        )
    )


def _validated_rows(plan: dict, depth_from_color: np.ndarray) -> np.ndarray:
    validated = list(plan.get("validated_candidates") or [])
    if not validated:
        return _row_from_pose(plan, depth_from_color)[None, :]
    selected_key = (
        int(plan["candidate_rank"]),
        str(plan["orientation_variant"]),
    )
    validated.sort(
        key=lambda item: 0
        if (
            int(item["candidate_rank"]),
            str(item["orientation_variant"]),
        ) == selected_key
        else 1
    )
    rows = []
    for item in validated:
        rows.append(
            _row_from_pose(
                {
                    "selected_candidate": item["candidate"],
                    "selected_color_camera_from_tcp": item[
                        "color_camera_from_tcp"
                    ],
                },
                depth_from_color,
            )
        )
    return np.asarray(rows, dtype=np.float64)


def _diagnostic_rows(result: dict) -> np.ndarray:
    values = []
    by_rank = {
        int(item["rank"]): item
        for item in result.get("frames", {}).get("depth_optical_frame", [])
    }
    for rank in sorted(by_rank):
        candidate = by_rank[rank]
        values.append(
            np.concatenate(
                (
                    [
                        float(candidate["score"]),
                        float(candidate["width_m"]),
                        float(candidate["height_m"]),
                        float(candidate["depth_m"]),
                    ],
                    np.asarray(candidate["rotation"], dtype=np.float64).reshape(-1),
                    np.asarray(candidate["translation_m"], dtype=np.float64),
                    [float(candidate.get("object_id", -1))],
                )
            )
        )
    return np.asarray(values, dtype=np.float64).reshape(-1, 17)


def main() -> int:
    args = arguments()
    result = json.loads(args.result.read_text(encoding="utf-8"))
    plan = json.loads(args.plan.read_text(encoding="utf-8"))
    with np.load(args.result.with_suffix(".npz")) as capture:
        scene_cloud = np.asarray(capture["scene_cloud"], dtype=np.float64)
        target_cloud = np.asarray(capture["target_cloud"], dtype=np.float64)
        color_bgr = np.asarray(capture["color_bgr"], dtype=np.uint8)
        color_from_depth = np.asarray(
            capture["color_from_depth"], dtype=np.float64
        )
    _, _, intrinsics_path = selected_camera_paths(
        __import__("yaml").safe_load(args.config.read_text(encoding="utf-8"))
    )
    color_intrinsic, color_distortion, _ = load_color_intrinsics(intrinsics_path)
    if plan.get("planning_success", False):
        selected = _validated_rows(plan, np.linalg.inv(color_from_depth))
        diagnostic = np.empty((0, 17), dtype=np.float64)
        metrics = plan.get("task_pose_metrics") or {}
        print(
            "FULL PATH VALIDATED: "
            f"{len(selected)} candidates, selected rank={plan['candidate_rank']}, "
            f"approach={metrics.get('approach_angle_from_support_normal_deg', float('nan')):.1f} deg, "
            f"jaw-axis-error={metrics.get('closing_axis_error_from_target_short_axis_deg', float('nan')):.1f} deg"
        )
    else:
        selected = np.empty((0, 17), dtype=np.float64)
        diagnostic = _diagnostic_rows(result)
        print("REJECTED: " + str(plan.get("details", plan.get("reason", "unknown"))))
    accepted = show_preview(
        scene_cloud,
        target_cloud,
        selected,
        diagnostic,
        GraspGroup,
        color_bgr,
        color_intrinsic,
        color_distortion,
        color_from_depth,
        full_path_validated=bool(plan.get("planning_success", False)),
    )
    return 0 if accepted else 2


if __name__ == "__main__":
    raise SystemExit(main())
