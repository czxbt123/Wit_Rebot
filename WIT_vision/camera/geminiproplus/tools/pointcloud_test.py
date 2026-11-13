#!/usr/bin/env python3
"""Capture one depth frame and save a metric XYZ point cloud."""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
from plyfile import PlyData, PlyElement

from camera import GeminiProPlusCamera


ROOT = Path(__file__).resolve().parents[1]


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", type=Path, default=ROOT / "config" / "camera.yaml")
    parser.add_argument("--output", type=Path, default=ROOT / "records" / "depth_points.ply")
    args = parser.parse_args()

    with GeminiProPlusCamera(args.config) as camera:
        bundle = None
        for _ in range(30):
            bundle = camera.read()
            if bundle is not None and bundle.depth_mm is not None:
                break
        if bundle is None or bundle.depth_mm is None:
            print("No depth frame received")
            return 4

        params = camera.camera_parameters()
        intrinsic = params.depth_intrinsic
        depth_m = bundle.depth_mm / 1000.0
        rows, cols = np.indices(depth_m.shape, dtype=np.float32)
        valid = np.isfinite(depth_m) & (depth_m > 0.1) & (depth_m < 5.0)
        z = depth_m[valid].astype(np.float32)
        x = ((cols[valid] - intrinsic.cx) * z / intrinsic.fx).astype(np.float32)
        y = ((rows[valid] - intrinsic.cy) * z / intrinsic.fy).astype(np.float32)
        vertices = np.empty(z.size, dtype=[("x", "f4"), ("y", "f4"), ("z", "f4")])
        vertices["x"], vertices["y"], vertices["z"] = x, y, z

        args.output.parent.mkdir(parents=True, exist_ok=True)
        PlyData([PlyElement.describe(vertices, "vertex")], text=False).write(args.output)
        print(f"Saved {z.size} points: {args.output}")
        return 0


if __name__ == "__main__":
    raise SystemExit(main())

