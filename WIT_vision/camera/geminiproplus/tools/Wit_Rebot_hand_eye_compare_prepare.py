#!/usr/bin/env python3
"""Freeze a gravity-teach dataset and build a same-pose replay plan."""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import shutil

import yaml


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_SOURCE = ROOT / "records" / "calibration" / "hand_eye"
DEFAULT_OUTPUT = ROOT / "records" / "calibration" / "hand_eye_compare"


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", type=Path, default=DEFAULT_SOURCE)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument(
        "--maximum-step-rad",
        type=float,
        default=0.20,
        help="maximum per-joint step between adjacent replay plan entries",
    )
    parser.add_argument(
        "--no-transits",
        action="store_true",
        help="store only taught capture poses and rely on Runtime trajectory limits",
    )
    parser.add_argument(
        "--exclude-sample-indices",
        default="",
        help="comma-separated one-based taught sample indices to omit",
    )
    parser.add_argument(
        "--plan-only",
        action="store_true",
        help="rewrite only plan.yaml in an existing comparison directory",
    )
    args = parser.parse_args()
    if args.maximum_step_rad <= 0.0:
        raise ValueError("--maximum-step-rad must be positive")
    excluded = {
        int(value.strip())
        for value in args.exclude_sample_indices.split(",")
        if value.strip()
    }
    source = args.source.expanduser().resolve()
    output = args.output.expanduser().resolve()
    manifest_path = source / "dataset.json"
    if not manifest_path.is_file():
        raise FileNotFoundError(manifest_path)
    data = json.loads(manifest_path.read_text(encoding="utf-8"))
    samples = data.get("samples")
    if not isinstance(samples, list) or len(samples) < 8:
        raise ValueError("reference dataset requires at least 8 samples")
    if any(value < 1 or value > len(samples) for value in excluded):
        raise ValueError("excluded sample index is outside the source dataset")

    gravity_output = output / "gravity"
    if gravity_output.exists() and not args.plan_only:
        raise FileExistsError(
            f"comparison reference already exists: {gravity_output}"
        )
    output.mkdir(parents=True, exist_ok=True)
    if args.plan_only:
        if not gravity_output.is_dir():
            raise FileNotFoundError(gravity_output)
    else:
        shutil.copytree(source, gravity_output)

    poses = []
    previous = [0.0] * 6
    maximum_step = 0.0
    capture_count = 0
    for index, sample in enumerate(samples, start=1):
        if index in excluded:
            continue
        joints = sample.get("joints_rad")
        if not isinstance(joints, list) or len(joints) != 6:
            raise ValueError(f"sample {index} has invalid joints_rad")
        joints = [float(value) for value in joints]
        full_step = max(
            abs(value - before) for value, before in zip(joints, previous)
        )
        segment_count = (
            1
            if args.no_transits
            else max(1, math.ceil(full_step / args.maximum_step_rad))
        )
        origin = previous
        for segment in range(1, segment_count):
            ratio = segment / segment_count
            transit = [
                before + ratio * (value - before)
                for value, before in zip(joints, origin)
            ]
            step = max(
                abs(value - before)
                for value, before in zip(transit, previous)
            )
            maximum_step = max(maximum_step, step)
            poses.append(
                {
                    "name": f"transit_{index:02d}_{segment:02d}",
                    "capture": False,
                    "joints_rad": transit,
                    "maximum_step_from_previous_rad": step,
                }
            )
            previous = transit
        step = max(abs(value - before) for value, before in zip(joints, previous))
        maximum_step = max(maximum_step, step)
        poses.append(
            {
                "name": f"teach_{index:02d}",
                "capture": True,
                "joints_rad": joints,
                "maximum_step_from_previous_rad": step,
            }
        )
        previous = joints
        capture_count += 1

    plan = {
        "schema_version": 1,
        "mode": "full",
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "purpose": (
            "same taught joint targets for gravity/MIT/POS_VEL comparison; "
            + (
                "Runtime trajectory limits provide continuous transitions"
                if args.no_transits
                else "non-capture entries are interpolated safety transits"
            )
        ),
        "reference_dataset": str(gravity_output / "dataset.json"),
        "reference_sample_indices": [
            index for index in range(1, len(samples) + 1) if index not in excluded
        ],
        "excluded_sample_indices": sorted(excluded),
        "maximum_adjacent_step_rad": maximum_step,
        "poses": poses,
    }
    plan_path = output / "plan.yaml"
    plan_path.write_text(
        yaml.safe_dump(plan, sort_keys=False), encoding="utf-8"
    )
    print(f"Frozen gravity reference: {gravity_output}")
    print(f"Replay plan: {plan_path}")
    print(f"Motion poses: {len(poses)}")
    print(f"Capture poses: {capture_count}")
    print(f"Maximum adjacent per-joint step: {maximum_step:.6f} rad")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
