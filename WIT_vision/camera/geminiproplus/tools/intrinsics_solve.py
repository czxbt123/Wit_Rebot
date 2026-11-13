#!/usr/bin/env python3
"""Solve color intrinsics from the captured ChArUco dataset."""

from pathlib import Path

import numpy as np

from wit_vision.calibration import BoardSpec, CharucoObservation, calibrate_color_intrinsics
from wit_vision.calibration.config_io import write_intrinsics
from wit_vision.calibration.dataset import load_manifest


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "records" / "calibration" / "intrinsics" / "dataset.json"


def main() -> int:
    data = load_manifest(MANIFEST, "color_intrinsics")
    metadata = data["metadata"]
    board = BoardSpec(**metadata["board"])
    observations = [
        CharucoObservation(
            corners=np.asarray(sample["corners"], dtype=np.float32),
            ids=np.asarray(sample["ids"], dtype=np.int32),
            marker_count=0,
        )
        for sample in data["samples"]
    ]
    image_size = tuple(int(value) for value in metadata["image_size"])
    intrinsics, metrics = calibrate_color_intrinsics(observations, image_size, board)
    output = ROOT / "calibration" / "intrinsics.yaml"
    write_intrinsics(output, intrinsics, metrics, board.to_dict())
    print(f"Saved: {output}")
    print(f"Views: {metrics['view_count']}")
    print(f"RMS reprojection error: {metrics['rms_reprojection_error_px']:.4f} px")
    print(f"Maximum per-view RMS: {metrics['maximum_view_rms_px']:.4f} px")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
