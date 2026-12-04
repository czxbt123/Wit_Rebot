#!/usr/bin/env python3
"""Run a bounded RGB-D capture and report delivered frame rates."""

from __future__ import annotations

import argparse
import json
import time
from datetime import datetime, timezone
from pathlib import Path

from camera import GeminiProPlusCamera


ROOT = Path(__file__).resolve().parents[1]


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--seconds", type=float, default=10.0)
    parser.add_argument("--progress-seconds", type=float, default=60.0)
    parser.add_argument("--config", type=Path, default=ROOT / "config" / "camera.yaml")
    args = parser.parse_args()

    counts = {"captures": 0, "color_frames": 0, "depth_frames": 0, "timeouts": 0}
    color_shapes: set[tuple[int, ...]] = set()
    depth_shapes: set[tuple[int, ...]] = set()
    with GeminiProPlusCamera(args.config) as camera:
        started = time.monotonic()
        next_progress = started + args.progress_seconds
        while time.monotonic() - started < args.seconds:
            bundle = camera.read()
            if bundle is None:
                counts["timeouts"] += 1
                continue
            counts["captures"] += 1
            counts["color_frames"] += int(bundle.color_bgr is not None)
            counts["depth_frames"] += int(bundle.depth_mm is not None)
            if bundle.color_bgr is not None:
                color_shapes.add(bundle.color_bgr.shape)
            if bundle.depth_mm is not None:
                depth_shapes.add(bundle.depth_mm.shape)

            now = time.monotonic()
            if now >= next_progress:
                elapsed = now - started
                print(
                    f"Progress {elapsed:.0f}/{args.seconds:.0f}s: "
                    f"captures={counts['captures']}, timeouts={counts['timeouts']}",
                    flush=True,
                )
                next_progress = now + args.progress_seconds

    elapsed = time.monotonic() - started
    result = {
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "duration_s": elapsed,
        **counts,
        "color_fps": counts["color_frames"] / elapsed,
        "depth_fps": counts["depth_frames"] / elapsed,
        "color_shapes": [list(shape) for shape in sorted(color_shapes)],
        "depth_shapes": [list(shape) for shape in sorted(depth_shapes)],
    }
    output_dir = ROOT / "records" / "test_results"
    output_dir.mkdir(parents=True, exist_ok=True)
    output = output_dir / "stream_stability.json"
    output.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, indent=2))
    print(f"Saved: {output}")
    return 0 if counts["color_frames"] and counts["depth_frames"] else 4


if __name__ == "__main__":
    raise SystemExit(main())

