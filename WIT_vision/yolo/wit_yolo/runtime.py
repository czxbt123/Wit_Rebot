"""Ultralytics YOLOE adapter with explicit masks and no robot access."""

from __future__ import annotations

import os
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path
from typing import Iterator

import cv2
import numpy as np


@contextmanager
def _working_directory(path: Path) -> Iterator[None]:
    previous = Path.cwd()
    os.chdir(path)
    try:
        yield
    finally:
        os.chdir(previous)


@dataclass(frozen=True)
class Detection:
    class_name: str
    score: float
    bbox_xyxy: tuple[int, int, int, int]
    mask: np.ndarray

    def to_dict(self) -> dict:
        return {
            "class_name": self.class_name,
            "score": self.score,
            "bbox_xyxy": list(self.bbox_xyxy),
            "mask_pixels": int(np.count_nonzero(self.mask)),
        }


class YoloERuntime:
    """Load one prompted YOLOE segmentation model and return binary masks."""

    def __init__(
        self,
        weights: str | Path,
        text_encoder: str | Path,
        classes: list[str],
        device: str = "cuda:0",
        image_size: int = 960,
        confidence_threshold: float = 0.20,
        iou_threshold: float = 0.45,
    ) -> None:
        from ultralytics import YOLOE

        self.weights = Path(weights).resolve()
        self.text_encoder = Path(text_encoder).resolve()
        if not self.weights.is_file():
            raise FileNotFoundError(f"YOLOE weights not found: {self.weights}")
        if not self.text_encoder.is_file():
            raise FileNotFoundError(f"YOLOE text encoder not found: {self.text_encoder}")
        if not classes or any(not str(name).strip() for name in classes):
            raise ValueError("at least one non-empty target class is required")

        self.classes = [str(name).strip() for name in classes]
        self.device = device
        self.image_size = int(image_size)
        self.confidence_threshold = float(confidence_threshold)
        self.iou_threshold = float(iou_threshold)

        # Ultralytics resolves mobileclip2_b.ts from cwd or its global weights
        # directory. Keep both assets together and avoid hidden downloads.
        encoder_name = self.weights.parent / "mobileclip2_b.ts"
        if encoder_name.resolve() != self.text_encoder:
            raise ValueError("mobileclip2_b.ts must be stored beside the YOLOE weights")
        with _working_directory(self.weights.parent):
            self.model = YOLOE(str(self.weights))
            self.model.set_classes(self.classes)

    def detect(self, color_bgr: np.ndarray) -> list[Detection]:
        image = np.asarray(color_bgr)
        if image.ndim != 3 or image.shape[2] != 3:
            raise ValueError("color image must have shape HxWx3")
        results = self.model.predict(
            image,
            device=self.device,
            imgsz=self.image_size,
            conf=self.confidence_threshold,
            iou=self.iou_threshold,
            verbose=False,
        )
        if not results:
            return []
        result = results[0]
        boxes = getattr(result, "boxes", None)
        if boxes is None or len(boxes) == 0:
            return []

        mask_values = getattr(getattr(result, "masks", None), "data", None)
        detections: list[Detection] = []
        height, width = image.shape[:2]
        names = result.names
        for index, box in enumerate(boxes):
            xyxy = box.xyxy[0].detach().cpu().numpy()
            x1, y1, x2, y2 = np.rint(xyxy).astype(int)
            x1, x2 = int(np.clip(x1, 0, width - 1)), int(np.clip(x2, 0, width - 1))
            y1, y2 = int(np.clip(y1, 0, height - 1)), int(np.clip(y2, 0, height - 1))
            class_id = int(box.cls[0].item())
            score = float(box.conf[0].item())

            if mask_values is not None and index < len(mask_values):
                mask = mask_values[index].detach().cpu().numpy().astype(np.float32)
                if mask.shape != (height, width):
                    mask = cv2.resize(mask, (width, height), interpolation=cv2.INTER_LINEAR)
                binary = mask >= 0.5
            else:
                binary = np.zeros((height, width), dtype=bool)
                binary[y1 : y2 + 1, x1 : x2 + 1] = True
            detections.append(
                Detection(str(names[class_id]), score, (x1, y1, x2, y2), binary)
            )
        return detections

    @staticmethod
    def select(
        detections: list[Detection], target_class: str | None = None
    ) -> Detection | None:
        candidates = detections
        if target_class:
            normalized = target_class.strip().lower()
            candidates = [
                item for item in detections if item.class_name.strip().lower() == normalized
            ]
        return max(candidates, key=lambda item: item.score, default=None)


def banana_grasp_pixel(mask: np.ndarray) -> tuple[int, int]:
    """Choose a thick interior cross-section near the middle of the banana."""
    contours, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        raise ValueError("香蕉分割掩膜为空")
    contour = max(contours, key=cv2.contourArea)
    x, y, w, h = cv2.boundingRect(contour)
    crop = np.zeros((h, w), dtype=np.uint8)
    cv2.drawContours(crop, [contour], -1, 1, cv2.FILLED, offset=(-x, -y))
    crop &= mask[y:y+h, x:x+w].astype(bool)
    # Padding keeps the distance to the silhouette correct at the crop boundary.
    depth = cv2.distanceTransform(np.pad(crop, 1), cv2.DIST_L2, 5)[1:-1, 1:-1]
    rows, cols = np.nonzero(depth)
    points = np.column_stack((cols, rows))
    axis = np.linalg.eigh(np.cov(points.T))[1][:, -1] if len(points) > 1 else np.array([1., 0.])
    along = points @ axis
    # Restrict the search to a narrow central cross-section.  A broad middle
    # band on a curved banana can contain two equally thick lobes, causing the
    # marker to jump by centimetres between otherwise identical frames.
    low, high = np.quantile(along, [0.45, 0.55])
    middle = (along >= low) & (along <= high)
    candidates = points[middle] if middle.any() else points
    col, row = candidates[np.argmax(depth[candidates[:, 1], candidates[:, 0]])]
    return x + int(col), y + int(row)


def dilate_mask(mask: np.ndarray, pixels: int) -> np.ndarray:
    value = np.asarray(mask, dtype=np.uint8)
    if pixels <= 0:
        return value.astype(bool)
    size = pixels * 2 + 1
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (size, size))
    return cv2.dilate(value, kernel).astype(bool)


def erode_mask(mask: np.ndarray, pixels: int) -> np.ndarray:
    value = np.asarray(mask, dtype=np.uint8)
    if pixels <= 0:
        return value.astype(bool)
    size = pixels * 2 + 1
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (size, size))
    return cv2.erode(value, kernel).astype(bool)


def draw_detections(
    image_bgr: np.ndarray,
    detections: list[Detection],
    selected: Detection | None = None,
    show_masks: bool = True,
) -> np.ndarray:
    output = image_bgr.copy()
    for item in detections:
        active = item is selected
        color = (0, 255, 255) if active else (0, 200, 0)
        if show_masks:
            overlay = np.zeros_like(output)
            overlay[item.mask] = color
            output = cv2.addWeighted(output, 1.0, overlay, 0.25, 0.0)
        x1, y1, x2, y2 = item.bbox_xyxy
        cv2.rectangle(output, (x1, y1), (x2, y2), color, 3 if active else 2)
        cv2.putText(
            output,
            f"{item.class_name} {item.score:.2f}",
            (x1, max(24, y1 - 8)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            color,
            2,
            cv2.LINE_AA,
        )
    return output

