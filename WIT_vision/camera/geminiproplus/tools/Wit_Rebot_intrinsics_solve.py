#!/usr/bin/env python3
"""Solve color intrinsics from the captured ChArUco dataset."""

import argparse
import os
from pathlib import Path

import numpy as np

from wit_vision.calibration import BoardSpec, CharucoObservation, calibrate_color_intrinsics
from wit_vision.calibration.config_io import write_intrinsics
from wit_vision.calibration.dataset import load_manifest


ROOT = Path(os.environ.get("WIT_CAMERA_ROOT", Path(__file__).resolve().parents[1]))
MANIFEST = ROOT / "records" / "calibration" / "intrinsics" / "dataset.json"


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--maximum-view-rms",
        type=float,
        default=None,
        help="iteratively exclude views above this reprojection RMS in pixels",
    )
    parser.add_argument("--maximum-excluded-views", type=int, default=5)
    args = parser.parse_args()
    if args.maximum_view_rms is not None and args.maximum_view_rms <= 0.0:
        parser.error("--maximum-view-rms must be positive")
    if args.maximum_excluded_views < 0:
        parser.error("--maximum-excluded-views cannot be negative")

    data = load_manifest(MANIFEST, "color_intrinsics")
    metadata = data["metadata"]
    board = BoardSpec(**metadata["board"])
    samples = data["samples"]
    observations = [
        CharucoObservation(
            corners=np.asarray(sample["corners"], dtype=np.float32),
            ids=np.asarray(sample["ids"], dtype=np.int32),
            marker_count=0,
        )
        for sample in samples
    ]
    image_size = tuple(int(value) for value in metadata["image_size"])
    active_indices = list(range(len(observations)))
    excluded_views = []
    while True:
        active_observations = [observations[index] for index in active_indices]
        intrinsics, metrics = calibrate_color_intrinsics(
            active_observations, image_size, board
        )
        if args.maximum_view_rms is None:
            break
        worst_local_index = int(np.argmax(metrics["per_view_rms_px"]))
        worst_rms = float(metrics["per_view_rms_px"][worst_local_index])
        if worst_rms <= args.maximum_view_rms:
            break
        if len(excluded_views) >= args.maximum_excluded_views:
            print(
                "Refusing further rejection: maximum excluded-view count "
                f"{args.maximum_excluded_views} reached"
            )
            return 3
        if len(active_indices) <= 10:
            print("Refusing further rejection: at least ten views must remain")
            return 3
        source_index = active_indices.pop(worst_local_index)
        sample = samples[source_index]
        excluded_views.append(
            {
                "source_index": source_index,
                "sample_number": source_index + 1,
                "sample_id": sample.get("sample_id"),
                "image": sample.get("image"),
                "reprojection_rms_px_at_rejection": worst_rms,
                "reason": "per_view_rms_above_threshold",
            }
        )

    metrics["source_view_count"] = len(observations)
    metrics["used_view_count"] = len(active_indices)
    metrics["used_sample_ids"] = [samples[index].get("sample_id") for index in active_indices]
    metrics["excluded_views"] = excluded_views
    metrics["outlier_policy"] = {
        "maximum_view_rms_px": args.maximum_view_rms,
        "maximum_excluded_views": args.maximum_excluded_views,
        "method": "iterative_recalibration",
    }
    output = ROOT / "calibration" / "intrinsics.yaml"
    write_intrinsics(output, intrinsics, metrics, board.to_dict())
    print(f"Saved: {output}")
    print(
        f"Views: {metrics['used_view_count']} used / "
        f"{metrics['source_view_count']} captured"
    )
    for view in excluded_views:
        print(
            f"Excluded sample {view['sample_number']} ({view['sample_id']}): "
            f"{view['reprojection_rms_px_at_rejection']:.4f} px"
        )
    print(f"RMS reprojection error: {metrics['rms_reprojection_error_px']:.4f} px")
    print(f"Maximum per-view RMS: {metrics['maximum_view_rms_px']:.4f} px")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
