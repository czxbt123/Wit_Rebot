#!/usr/bin/env python3
"""Validate a saved hand-eye result against the static-board constraint."""

import argparse
import os
from pathlib import Path

import numpy as np
import yaml

from wit_vision.calibration.dataset import load_manifest
from wit_vision.calibration.hand_eye import HandEyeSample, evaluate_solution


ROOT = Path(os.environ.get("WIT_CAMERA_ROOT", Path(__file__).resolve().parents[1]))
REPOSITORY_ROOT = Path(__file__).resolve().parents[4]


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--result",
        type=Path,
        default=ROOT / "calibration" / "hand_eye.yaml",
        help="hand-eye result YAML to validate",
    )
    parser.add_argument("--maximum-translation-rms-mm", type=float, default=10.0)
    parser.add_argument("--maximum-rotation-rms-deg", type=float, default=1.0)
    args = parser.parse_args()
    result_path = args.result.expanduser().resolve()
    result = yaml.safe_load(result_path.read_text(encoding="utf-8")) or {}
    manifest_path = Path(result["dataset"]).expanduser()
    if not manifest_path.is_absolute():
        manifest_path = (REPOSITORY_ROOT / manifest_path).resolve()
    data = load_manifest(manifest_path, "eye_in_hand")
    sample_filter = result.get("sample_filter", {})
    excluded = set(sample_filter.get("excluded_one_based_indices", []))
    maximum_reprojection_error = float(
        sample_filter.get("maximum_reprojection_error_px", float("inf"))
    )
    samples = [
        HandEyeSample.from_dict(sample)
        for index, sample in enumerate(data["samples"], start=1)
        if index not in excluded
        if sample.get("reprojection_error_px", float("inf"))
        <= maximum_reprojection_error
    ]
    if len(samples) < 8:
        print(f"Need at least 8 usable samples; found {len(samples)}")
        return 2
    transform = np.asarray(
        result["selected"]["gripper_from_camera"], dtype=np.float64
    )
    metrics = evaluate_solution(samples, transform)
    translation_mm = metrics["static_board_translation_rms_m"] * 1000.0
    rotation_deg = metrics["static_board_rotation_rms_deg"]
    print(yaml.safe_dump(metrics, sort_keys=False))
    print(f"Result: {result_path}")
    print(f"Dataset: {manifest_path}")
    print(f"Usable samples: {len(samples)}")
    passed = (
        translation_mm <= args.maximum_translation_rms_mm
        and rotation_deg <= args.maximum_rotation_rms_deg
    )
    print("Validation:", "PASS" if passed else "FAIL")
    return 0 if passed else 4


if __name__ == "__main__":
    raise SystemExit(main())
