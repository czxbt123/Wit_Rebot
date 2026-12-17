#!/usr/bin/env python3
"""Solve all OpenCV Eye-in-Hand methods and select by static-board residual."""

import argparse
import copy
from datetime import datetime, timezone
import os
from pathlib import Path

import numpy as np
import yaml

from wit_vision.calibration.dataset import load_manifest
from wit_vision.calibration.hand_eye import (
    HandEyeSample,
    robust_upper_outlier_mask,
    solve_all_methods,
    static_board_residuals,
)
from wit_vision.geometry.transforms import rotation_error_deg


ROOT = Path(os.environ.get("WIT_CAMERA_ROOT", Path(__file__).resolve().parents[1]))
MANIFEST = ROOT / "records" / "calibration" / "hand_eye" / "dataset.json"


def _comma_separated_floats(text: str, count: int, label: str) -> np.ndarray:
    try:
        values = np.asarray(
            [float(value.strip()) for value in text.split(",")], dtype=np.float64
        )
    except ValueError as error:
        raise argparse.ArgumentTypeError(f"{label} must contain numbers") from error
    if values.shape != (count,) or not np.all(np.isfinite(values)):
        raise argparse.ArgumentTypeError(
            f"{label} must contain exactly {count} finite comma-separated values"
        )
    return values


def _sample_indices(text: str) -> set[int]:
    if not text.strip():
        return set()
    try:
        indices = {int(value.strip()) for value in text.split(",")}
    except ValueError as error:
        raise argparse.ArgumentTypeError(
            "--exclude-samples must contain one-based integer indices"
        ) from error
    if any(index < 1 for index in indices):
        raise argparse.ArgumentTypeError(
            "--exclude-samples indices must be one-based and positive"
        )
    return indices


def _recompute_robot_poses(samples: list[dict], corrections: np.ndarray) -> list[dict]:
    if np.allclose(corrections, 0.0):
        return samples
    from wit_pinocchio.kinematics import (
        compute_fk,
        get_arm_joint_count,
        load_robot_model,
        pad_q_for_model,
    )

    model = load_robot_model()
    arm_joint_count = get_arm_joint_count(model)
    if arm_joint_count != len(corrections):
        raise ValueError(
            f"robot has {arm_joint_count} arm joints, but "
            f"{len(corrections)} corrections were supplied"
        )
    corrected = []
    for index, original in enumerate(samples, start=1):
        joints = np.asarray(original.get("joints_rad"), dtype=np.float64)
        if joints.shape != corrections.shape or not np.all(np.isfinite(joints)):
            raise ValueError(f"sample {index} has no usable joints_rad vector")
        model_q = pad_q_for_model(
            model, joints + corrections, controlled_joints=arm_joint_count
        )
        _, _, base_from_gripper = compute_fk(model, model_q)
        sample = copy.deepcopy(original)
        sample["base_from_gripper"] = base_from_gripper.tolist()
        corrected.append(sample)
    return corrected


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--maximum-reprojection-error", type=float, default=1.0)
    parser.add_argument("--manifest", type=Path, default=MANIFEST)
    parser.add_argument(
        "--exclude-samples",
        default="",
        help="one-based dataset sample indices to exclude, separated by commas",
    )
    parser.add_argument(
        "--auto-exclude-outliers",
        action="store_true",
        help=(
            "iteratively reject static-board residual outliers with a robust "
            "median/MAD rule before the final solve"
        ),
    )
    parser.add_argument(
        "--outlier-mad-scale",
        type=float,
        default=3.0,
        help="robust one-sided outlier threshold in scaled MAD units (default: 3)",
    )
    parser.add_argument(
        "--maximum-auto-exclusions",
        type=int,
        default=3,
        help="safety cap for automatic exclusions (default: 3)",
    )
    parser.add_argument(
        "--joint-angle-corrections",
        default="0,0,0,0,0,0",
        help=(
            "six model-coordinate corrections added to recorded joints_rad before "
            "FK, in radians; intended for offline kinematic diagnosis"
        ),
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=ROOT / "calibration" / "hand_eye.yaml",
    )
    args = parser.parse_args()
    excluded = _sample_indices(args.exclude_samples)
    manually_excluded = set(excluded)
    if args.outlier_mad_scale <= 0.0:
        parser.error("--outlier-mad-scale must be positive")
    if args.maximum_auto_exclusions < 0:
        parser.error("--maximum-auto-exclusions must be non-negative")
    corrections = _comma_separated_floats(
        args.joint_angle_corrections, 6, "--joint-angle-corrections"
    )
    manifest_path = args.manifest.expanduser().resolve()
    data = load_manifest(manifest_path, "eye_in_hand")
    corrected_samples = _recompute_robot_poses(data["samples"], corrections)
    reprojection_excluded = {
        index
        for index, sample in enumerate(corrected_samples, start=1)
        if sample.get("reprojection_error_px", float("inf"))
        > args.maximum_reprojection_error
    }

    def usable_samples() -> tuple[list[int], list[HandEyeSample]]:
        indexed = [
            (index, HandEyeSample.from_dict(sample))
            for index, sample in enumerate(corrected_samples, start=1)
            if index not in excluded
            if index not in reprojection_excluded
        ]
        return [item[0] for item in indexed], [item[1] for item in indexed]

    sample_indices, samples = usable_samples()
    if len(samples) < 8:
        print(f"Need at least 8 usable samples; found {len(samples)}")
        return 2

    auto_excluded: list[int] = []
    outlier_iterations: list[dict] = []
    solutions = solve_all_methods(samples)
    if args.auto_exclude_outliers:
        while len(auto_excluded) < args.maximum_auto_exclusions and len(samples) > 8:
            best_iteration = solutions[0]
            translation_residuals, rotation_residuals = static_board_residuals(
                samples, best_iteration.gripper_from_camera
            )
            translation_mask, translation_stats = robust_upper_outlier_mask(
                translation_residuals,
                mad_scale=args.outlier_mad_scale,
                minimum_scale=0.00025,
            )
            rotation_mask, rotation_stats = robust_upper_outlier_mask(
                rotation_residuals,
                mad_scale=args.outlier_mad_scale,
                minimum_scale=0.02,
            )
            candidate_positions = np.flatnonzero(translation_mask | rotation_mask)
            if candidate_positions.size == 0:
                break

            translation_scale = max(translation_stats["robust_sigma"], 1e-12)
            rotation_scale = max(rotation_stats["robust_sigma"], 1e-12)
            robust_scores = np.maximum(
                (translation_residuals - translation_stats["median"])
                / translation_scale,
                (rotation_residuals - rotation_stats["median"])
                / rotation_scale,
            )
            position = int(
                candidate_positions[
                    np.argmax(robust_scores[candidate_positions])
                ]
            )
            dataset_index = sample_indices[position]
            iteration = {
                "excluded_one_based_index": dataset_index,
                "method_before_exclusion": best_iteration.method,
                "translation_residual_m": float(translation_residuals[position]),
                "rotation_residual_deg": float(rotation_residuals[position]),
                "translation_threshold_m": translation_stats["threshold"],
                "rotation_threshold_deg": rotation_stats["threshold"],
                "robust_score": float(robust_scores[position]),
                "score_before_exclusion": best_iteration.score,
            }
            excluded.add(dataset_index)
            next_sample_indices, next_samples = usable_samples()
            next_solutions = solve_all_methods(next_samples)
            iteration["score_after_exclusion"] = next_solutions[0].score
            if next_solutions[0].score >= best_iteration.score:
                excluded.remove(dataset_index)
                iteration["accepted"] = False
                outlier_iterations.append(iteration)
                print(
                    f"Rejected automatic exclusion of sample {dataset_index}: "
                    "the hand-eye score did not improve"
                )
                break
            iteration["accepted"] = True
            auto_excluded.append(dataset_index)
            sample_indices, samples = next_sample_indices, next_samples
            solutions = next_solutions
            outlier_iterations.append(iteration)
            print(
                "Auto-excluded sample "
                f"{dataset_index}: translation={translation_residuals[position] * 1000:.3f} mm "
                f"(threshold={translation_stats['threshold'] * 1000:.3f} mm), "
                f"rotation={rotation_residuals[position]:.4f} deg "
                f"(threshold={rotation_stats['threshold']:.4f} deg)"
            )

    reference = samples[0].base_from_gripper
    rotation_span = max(
        rotation_error_deg(reference[:3, :3], sample.base_from_gripper[:3, :3])
        for sample in samples
    )
    translations = np.array([sample.base_from_gripper[:3, 3] for sample in samples])
    translation_span = float(np.max(np.linalg.norm(translations - translations[0], axis=1)))
    best = solutions[0]
    output = args.output.expanduser().resolve()
    result = {
        "schema_version": 1,
        "calibration_type": "eye_in_hand",
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "frames": {
            "result": "gripper_from_camera",
            "meaning": "maps color-camera optical-frame points into the gripper frame",
        },
        "dataset": str(manifest_path),
        "sample_filter": {
            "excluded_one_based_indices": sorted(excluded),
            "manual_excluded_one_based_indices": sorted(manually_excluded),
            "automatic_outlier_rejection": {
                "enabled": bool(args.auto_exclude_outliers),
                "mad_scale": args.outlier_mad_scale,
                "maximum_exclusions": args.maximum_auto_exclusions,
                "excluded_one_based_indices": auto_excluded,
                "iterations": outlier_iterations,
            },
            "reprojection_excluded_one_based_indices": sorted(reprojection_excluded),
            "maximum_reprojection_error_px": args.maximum_reprojection_error,
        },
        "kinematic_diagnosis": {
            "joint_angle_corrections_rad": corrections.tolist(),
            "applied_to_recorded_joints_before_fk": True,
            "active_runtime_calibration_modified": False,
        },
        "pose_diversity": {
            "maximum_rotation_from_first_deg": rotation_span,
            "maximum_translation_from_first_m": translation_span,
        },
        "selected": best.to_dict(),
        "all_methods": [solution.to_dict() for solution in solutions],
    }
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(yaml.safe_dump(result, sort_keys=False), encoding="utf-8")
    print(f"Saved: {output}")
    print(f"Selected: {best.method}")
    print(f"Static-board translation RMS: {best.board_translation_rms_m * 1000:.3f} mm")
    print(f"Static-board rotation RMS: {best.board_rotation_rms_deg:.4f} deg")
    if rotation_span < 20.0:
        print("WARNING: pose rotation span is below 20 degrees")
    if translation_span < 0.05:
        print("WARNING: pose translation span is below 50 mm")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
