#!/usr/bin/env python3
"""Solve all OpenCV Eye-in-Hand methods and select by static-board residual."""

import argparse
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import yaml

from wit_vision.calibration.dataset import load_manifest
from wit_vision.calibration.hand_eye import HandEyeSample, solve_all_methods
from wit_vision.geometry.transforms import rotation_error_deg


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "records" / "calibration" / "hand_eye" / "dataset.json"


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--maximum-reprojection-error", type=float, default=1.0)
    args = parser.parse_args()
    data = load_manifest(MANIFEST, "eye_in_hand")
    samples = [
        HandEyeSample.from_dict(sample)
        for sample in data["samples"]
        if sample.get("reprojection_error_px", float("inf"))
        <= args.maximum_reprojection_error
    ]
    if len(samples) < 8:
        print(f"Need at least 8 usable samples; found {len(samples)}")
        return 2

    reference = samples[0].base_from_gripper
    rotation_span = max(
        rotation_error_deg(reference[:3, :3], sample.base_from_gripper[:3, :3])
        for sample in samples
    )
    translations = np.array([sample.base_from_gripper[:3, 3] for sample in samples])
    translation_span = float(np.max(np.linalg.norm(translations - translations[0], axis=1)))
    solutions = solve_all_methods(samples)
    best = solutions[0]
    output = ROOT / "calibration" / "hand_eye.yaml"
    result = {
        "schema_version": 1,
        "calibration_type": "eye_in_hand",
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "frames": {
            "result": "gripper_from_camera",
            "meaning": "maps color-camera optical-frame points into the gripper frame",
        },
        "dataset": str(MANIFEST.relative_to(ROOT)),
        "pose_diversity": {
            "maximum_rotation_from_first_deg": rotation_span,
            "maximum_translation_from_first_m": translation_span,
        },
        "selected": best.to_dict(),
        "all_methods": [solution.to_dict() for solution in solutions],
    }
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
