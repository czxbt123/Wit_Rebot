#!/usr/bin/env python3
"""Validate a saved hand-eye result against the static-board constraint."""

import argparse
from pathlib import Path

import numpy as np
import yaml

from wit_vision.calibration.dataset import load_manifest
from wit_vision.calibration.hand_eye import HandEyeSample, evaluate_solution


ROOT = Path(__file__).resolve().parents[1]


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--maximum-translation-rms-mm", type=float, default=10.0)
    parser.add_argument("--maximum-rotation-rms-deg", type=float, default=1.0)
    args = parser.parse_args()
    result_path = ROOT / "calibration" / "hand_eye.yaml"
    result = yaml.safe_load(result_path.read_text(encoding="utf-8")) or {}
    manifest_path = ROOT / result["dataset"]
    data = load_manifest(manifest_path, "eye_in_hand")
    samples = [HandEyeSample.from_dict(sample) for sample in data["samples"]]
    transform = np.asarray(
        result["selected"]["gripper_from_camera"], dtype=np.float64
    )
    metrics = evaluate_solution(samples, transform)
    translation_mm = metrics["static_board_translation_rms_m"] * 1000.0
    rotation_deg = metrics["static_board_rotation_rms_deg"]
    print(yaml.safe_dump(metrics, sort_keys=False))
    passed = (
        translation_mm <= args.maximum_translation_rms_mm
        and rotation_deg <= args.maximum_rotation_rms_deg
    )
    print("Validation:", "PASS" if passed else "FAIL")
    return 0 if passed else 4


if __name__ == "__main__":
    raise SystemExit(main())
