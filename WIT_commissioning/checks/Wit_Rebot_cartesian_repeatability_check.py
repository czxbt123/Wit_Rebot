#!/usr/bin/env python3
"""Evaluate repeated TCP samples without confusing repeatability and accuracy.

CSV columns: target_id,x_m,y_m,z_m. Coordinates should come from an external
measurement system for a physical repeatability claim. Encoder-derived FK can
be analysed for debugging, but it is reported explicitly as model-estimated.

This is a practical commissioning statistic, not an ISO 9283 certification.
"""

from __future__ import annotations

import argparse
import csv
import math
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class Sample:
    x: float
    y: float
    z: float


def _finite_float(row: dict[str, str], key: str, line: int) -> float:
    try:
        value = float(row[key])
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(f"第{line}行的{key}无效") from exc
    if not math.isfinite(value):
        raise ValueError(f"第{line}行的{key}必须是有限数")
    return value


def load_samples(path: Path) -> dict[str, list[Sample]]:
    groups: dict[str, list[Sample]] = defaultdict(list)
    with path.open(newline="", encoding="utf-8-sig") as stream:
        reader = csv.DictReader(stream)
        required = {"target_id", "x_m", "y_m", "z_m"}
        if reader.fieldnames is None or not required.issubset(reader.fieldnames):
            raise ValueError("CSV必须包含target_id,x_m,y_m,z_m")
        for line, row in enumerate(reader, start=2):
            target = row["target_id"].strip()
            if not target:
                raise ValueError(f"第{line}行的target_id为空")
            groups[target].append(
                Sample(
                    _finite_float(row, "x_m", line),
                    _finite_float(row, "y_m", line),
                    _finite_float(row, "z_m", line),
                )
            )
    if not groups:
        raise ValueError("CSV没有测量样本")
    return dict(groups)


def evaluate(samples: list[Sample]) -> tuple[Sample, float, float, tuple[float, ...]]:
    count = len(samples)
    center = Sample(
        sum(item.x for item in samples) / count,
        sum(item.y for item in samples) / count,
        sum(item.z for item in samples) / count,
    )
    radii = tuple(
        math.sqrt(
            (item.x - center.x) ** 2
            + (item.y - center.y) ** 2
            + (item.z - center.z) ** 2
        )
        for item in samples
    )
    rms = math.sqrt(sum(radius * radius for radius in radii) / count)
    return center, max(radii), rms, radii


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument(
        "--measurement-source",
        required=True,
        choices=("external", "encoder_fk"),
        help="external可用于实机重复性；encoder_fk只用于模型/编码器诊断",
    )
    # WIT当前的实机重复定位验收目标为0.2mm。
    parser.add_argument("--limit-mm", type=float, default=0.2)
    parser.add_argument("--minimum-samples", type=int, default=10)
    args = parser.parse_args()

    if not math.isfinite(args.limit_mm) or args.limit_mm <= 0.0:
        parser.error("--limit-mm必须大于0")
    if args.minimum_samples < 2:
        parser.error("--minimum-samples必须至少为2")

    groups = load_samples(args.csv.resolve())
    source_label = (
        "外部测量" if args.measurement_source == "external" else "编码器+FK估算"
    )
    print(f"测量来源：{source_label}")
    if args.measurement_source == "encoder_fk":
        print("注意：该结果不能作为机械臂物理TCP重复定位精度声明。")

    passed = True
    for target, samples in sorted(groups.items()):
        if len(samples) < args.minimum_samples:
            print(
                f"{target}: FAIL，样本数{len(samples)} < {args.minimum_samples}"
            )
            passed = False
            continue
        center, maximum, rms, _ = evaluate(samples)
        maximum_mm = maximum * 1000.0
        rms_mm = rms * 1000.0
        target_passed = maximum_mm <= args.limit_mm
        passed = passed and target_passed
        print(
            f"{target}: n={len(samples)} centroid="
            f"[{center.x:.6f},{center.y:.6f},{center.z:.6f}]m "
            f"max_radius={maximum_mm:.4f}mm rms_radius={rms_mm:.4f}mm "
            f"result={'PASS' if target_passed else 'FAIL'}"
        )

    print(f"结论：{'PASS' if passed else 'FAIL'}（非ISO 9283认证）")
    return 0 if passed else 2


if __name__ == "__main__":
    raise SystemExit(main())
