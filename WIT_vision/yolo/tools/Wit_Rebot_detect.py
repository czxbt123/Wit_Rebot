#!/usr/bin/env python3
"""Run one YOLOE segmentation on an image or a live configured RGB-D frame."""

from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime
from pathlib import Path

import cv2
import yaml

ROOT = Path(__file__).resolve().parents[1]
VISION = ROOT.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(VISION))

from wit_yolo.runtime import YoloERuntime, draw_detections  # noqa: E402
from wit_vision.camera import open_camera  # noqa: E402
from wit_vision.camera.selection import selected_camera_paths  # noqa: E402


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=ROOT / "config/yoloe.yaml")
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--image", type=Path)
    source.add_argument("--live", action="store_true")
    parser.add_argument("--class", dest="classes", action="append")
    parser.add_argument("--target-class")
    parser.add_argument("--device", help="override model.device, for example cpu")
    parser.add_argument("--output", type=Path)
    return parser.parse_args()


def resolve(value: str | Path) -> Path:
    path = Path(value).expanduser()
    return path if path.is_absolute() else (ROOT / path).resolve()


def capture_live(camera_config: Path):
    with open_camera(camera_config) as camera:
        frame = None
        for _ in range(120):
            candidate = camera.read(2000)
            if candidate is not None and candidate.color_bgr is not None:
                frame = candidate
        if frame is None or frame.color_bgr is None:
            raise RuntimeError("configured RGB-D camera did not return a color frame")
        return frame.color_bgr, camera.__class__.__name__


def main() -> None:
    args = parse_args()
    cfg = yaml.safe_load(args.config.read_text(encoding="utf-8"))
    if args.image:
        image = cv2.imread(str(args.image), cv2.IMREAD_COLOR)
        if image is None:
            raise RuntimeError(f"cannot read image: {args.image}")
        source = str(args.image)
    else:
        image, backend_name = capture_live(selected_camera_paths(cfg, base=ROOT)[0])
        source = f"{backend_name}_live"

    model_cfg = cfg["model"]
    classes = args.classes or list(cfg["classes"])
    if args.target_class and args.target_class.lower() not in {
        name.lower() for name in classes
    }:
        classes.insert(0, args.target_class)
    runtime = YoloERuntime(
        resolve(model_cfg["weights"]),
        resolve(model_cfg["text_encoder"]),
        classes,
        str(args.device or model_cfg["device"]),
        int(model_cfg["image_size"]),
        float(model_cfg["confidence_threshold"]),
        float(model_cfg["iou_threshold"]),
    )
    detections = runtime.detect(image)
    selected = runtime.select(detections, args.target_class)
    annotated = draw_detections(image, detections, selected)

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    output = args.output or resolve(cfg["output"]["directory"]) / f"yoloe_{stamp}.png"
    output.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(output), annotated)
    metadata = {
        "schema_version": 1,
        "source": source,
        "classes": classes,
        "detections": [item.to_dict() for item in detections],
        "selected": selected.to_dict() if selected else None,
        "safety": "vision only; no robot command was issued",
    }
    output.with_suffix(".json").write_text(json.dumps(metadata, indent=2), encoding="utf-8")
    print(f"detections={len(detections)} selected={selected.class_name if selected else 'none'}")
    print(f"saved: {output}")


if __name__ == "__main__":
    main()

