#!/usr/bin/env python3
"""Compare gravity-teach, MIT and POS_VEL hand-eye datasets."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import yaml

from wit_vision.calibration.hand_eye import HandEyeSample, solve_all_methods
from wit_vision.geometry.transforms import average_transforms, rotation_error_deg


ROOT = Path(__file__).resolve().parents[1]
COMPARE = ROOT / "records" / "calibration" / "hand_eye_compare"


def _load_dataset(name: str) -> dict:
    path = COMPARE / name / "dataset.json"
    data = json.loads(path.read_text(encoding="utf-8"))
    if len(data.get("samples", [])) < 8:
        raise ValueError(f"{name}: insufficient samples")
    return data


def _select_reference_samples(data: dict, indices: list[int]) -> dict:
    samples = data["samples"]
    if len(samples) == len(indices):
        selected = samples
    elif indices and max(indices) <= len(samples):
        selected = [samples[index - 1] for index in indices]
    else:
        raise ValueError("dataset cannot be aligned to plan reference indices")
    return {**data, "samples": selected}


def _solve(samples: list[dict]) -> dict:
    solutions = solve_all_methods(
        [HandEyeSample.from_dict(sample) for sample in samples]
    )
    return {
        "selected": solutions[0].to_dict(),
        "all_methods": [solution.to_dict() for solution in solutions],
    }


def _vision_quality(samples: list[dict]) -> dict:
    reprojection = np.asarray(
        [float(sample["reprojection_error_px"]) for sample in samples]
    )
    corners = np.asarray([int(sample["corner_count"]) for sample in samples])
    return {
        "reprojection_median_px": float(np.median(reprojection)),
        "reprojection_max_px": float(np.max(reprojection)),
        "corner_count_median": float(np.median(corners)),
        "corner_count_minimum": int(np.min(corners)),
    }


def _tracking(samples: list[dict], poses: list[dict]) -> dict:
    target = np.asarray([pose["joints_rad"] for pose in poses], dtype=float)
    actual = np.asarray([sample["joints_rad"] for sample in samples], dtype=float)
    if target.shape != actual.shape:
        raise ValueError("plan and dataset sample counts differ")
    error = actual - target
    return {
        "joint_error_rms_rad": float(np.sqrt(np.mean(error * error))),
        "joint_error_max_abs_rad": float(np.max(np.abs(error))),
        "per_joint_rms_rad": np.sqrt(np.mean(error * error, axis=0)).tolist(),
    }


def _pose_match(reference: list[dict], samples: list[dict]) -> dict:
    if len(reference) != len(samples):
        raise ValueError("comparison datasets have different sample counts")
    translations = []
    rotations = []
    for expected, actual in zip(reference, samples):
        expected_transform = np.asarray(expected["base_from_gripper"], dtype=float)
        actual_transform = np.asarray(actual["base_from_gripper"], dtype=float)
        translations.append(
            np.linalg.norm(actual_transform[:3, 3] - expected_transform[:3, 3])
        )
        rotations.append(
            rotation_error_deg(
                expected_transform[:3, :3], actual_transform[:3, :3]
            )
        )
    translations = np.asarray(translations)
    rotations = np.asarray(rotations)
    return {
        "translation_rms_mm": float(
            np.sqrt(np.mean(translations * translations)) * 1000.0
        ),
        "translation_max_mm": float(np.max(translations) * 1000.0),
        "rotation_rms_deg": float(np.sqrt(np.mean(rotations * rotations))),
        "rotation_max_deg": float(np.max(rotations)),
    }


def _worst_samples(samples: list[dict], solution: dict) -> list[dict]:
    gripper_from_camera = np.asarray(
        solution["selected"]["gripper_from_camera"], dtype=float
    )
    base_from_targets = [
        np.asarray(sample["base_from_gripper"], dtype=float)
        @ gripper_from_camera
        @ np.asarray(sample["camera_from_target"], dtype=float)
        for sample in samples
    ]
    mean = average_transforms(base_from_targets)
    ranked = []
    for index, (sample, transform) in enumerate(
        zip(samples, base_from_targets), start=1
    ):
        ranked.append(
            {
                "index": index,
                "translation_error_mm": float(
                    np.linalg.norm(transform[:3, 3] - mean[:3, 3]) * 1000.0
                ),
                "rotation_error_deg": rotation_error_deg(
                    mean[:3, :3], transform[:3, :3]
                ),
                "reprojection_error_px": float(
                    sample["reprojection_error_px"]
                ),
            }
        )
    return sorted(
        ranked, key=lambda value: value["translation_error_mm"], reverse=True
    )[:7]


def main() -> int:
    plan = yaml.safe_load((COMPARE / "plan.yaml").read_text(encoding="utf-8"))
    poses = plan["poses"]
    capture_poses = [pose for pose in poses if bool(pose.get("capture", False))]
    reference_indices = [
        int(value)
        for value in plan.get(
            "reference_sample_indices", range(1, len(capture_poses) + 1)
        )
    ]
    raw_datasets = {
        name: _load_dataset(name) for name in ("gravity", "mit", "posvel")
    }
    datasets = {
        name: _select_reference_samples(data, reference_indices)
        for name, data in raw_datasets.items()
    }
    sample_count = len(datasets["gravity"]["samples"])
    if any(len(data["samples"]) != sample_count for data in datasets.values()):
        raise ValueError("all comparison datasets must have the same sample count")
    if len(capture_poses) != sample_count:
        raise ValueError("plan capture count and dataset sample counts differ")

    report = {
        "schema_version": 1,
        "sample_count": sample_count,
        "reference_sample_indices": reference_indices,
        "excluded_sample_indices": plan.get("excluded_sample_indices", []),
        "subsets": {},
        "mode_metrics": {},
        "pose_match_against_gravity_teach": {},
        "worst_samples": {},
    }
    subset_starts = [("all_samples", 0)]
    if not report["excluded_sample_indices"]:
        subset_starts.append(("without_first", 1))
    for subset_name, start in subset_starts:
        report["subsets"][subset_name] = {
            mode: _solve(data["samples"][start:])
            for mode, data in datasets.items()
        }
    for mode, data in datasets.items():
        metrics = {"vision": _vision_quality(data["samples"])}
        if mode != "gravity":
            metrics["tracking"] = _tracking(data["samples"], capture_poses)
            report["pose_match_against_gravity_teach"][mode] = _pose_match(
                datasets["gravity"]["samples"], data["samples"]
            )
        report["mode_metrics"][mode] = metrics
        report["worst_samples"][mode] = _worst_samples(
            data["samples"], report["subsets"]["all_samples"][mode]
        )

    top_four_sets = [
        {item["index"] for item in values[:4]}
        for values in report["worst_samples"].values()
    ]
    report["common_top_four_outlier_indices"] = sorted(
        set.intersection(*top_four_sets)
    )

    yaml_path = COMPARE / "comparison.yaml"
    yaml_path.write_text(yaml.safe_dump(report, sort_keys=False), encoding="utf-8")

    lines = [
        "# Hand-eye control-mode comparison",
        "",
        f"Common taught targets: {sample_count}",
        "Excluded original sample indices: "
        + (
            ", ".join(str(value) for value in report["excluded_sample_indices"])
            if report["excluded_sample_indices"]
            else "none"
        ),
        "",
        "| Subset | Mode | Method | Translation RMS | Rotation RMS |",
        "|---|---|---:|---:|---:|",
    ]
    for subset_name, modes in report["subsets"].items():
        for mode, result in modes.items():
            selected = result["selected"]
            metrics = selected["metrics"]
            lines.append(
                f"| {subset_name} | {mode} | {selected['method']} | "
                f"{metrics['static_board_translation_rms_m'] * 1000.0:.3f} mm | "
                f"{metrics['static_board_rotation_rms_deg']:.4f} deg |"
            )
    lines.extend(
        [
            "",
            "| Mode | Joint RMS | Max joint error | Reprojection median |",
            "|---|---:|---:|---:|",
        ]
    )
    for mode in ("gravity", "mit", "posvel"):
        mode_metrics = report["mode_metrics"][mode]
        tracking = mode_metrics.get("tracking")
        rms = "reference" if tracking is None else f"{tracking['joint_error_rms_rad']:.5f} rad"
        maximum = "reference" if tracking is None else f"{tracking['joint_error_max_abs_rad']:.5f} rad"
        lines.append(
            f"| {mode} | {rms} | {maximum} | "
            f"{mode_metrics['vision']['reprojection_median_px']:.3f} px |"
        )
    lines.extend(
        [
            "",
            "Common top-four pose outliers: "
            + ", ".join(
                str(value) for value in report["common_top_four_outlier_indices"]
            ),
            "",
            "| Replay mode | Translation RMS from taught pose | "
            "Rotation RMS from taught pose |",
            "|---|---:|---:|",
        ]
    )
    for mode in ("mit", "posvel"):
        match = report["pose_match_against_gravity_teach"][mode]
        lines.append(
            f"| {mode} | {match['translation_rms_mm']:.3f} mm | "
            f"{match['rotation_rms_deg']:.4f} deg |"
        )
    markdown_path = COMPARE / "COMPARISON.md"
    markdown_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(markdown_path.read_text(encoding="utf-8"))
    print(f"Saved: {yaml_path}")
    print(f"Saved: {markdown_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
