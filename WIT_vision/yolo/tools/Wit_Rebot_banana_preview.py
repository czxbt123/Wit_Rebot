#!/usr/bin/env python3
"""香蕉 Demo 的实时预览。确认后只显示视频，电机由调用方管理。"""

import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import select
import sys
import time

import cv2
import numpy as np
import yaml

VISION = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(VISION / "graspnet/tools"))
sys.path.insert(0, str(VISION / "yolo"))
from Wit_Rebot_infer import (
    load_factory,
    scale_intrinsics,
    selected_camera_paths,
    target_detector,
)
from wit_vision.camera import open_camera
from wit_vision.preview_layout import screen_at, split_view
from wit_yolo.runtime import banana_grasp_pixel


STARTUP_FRAME_TIMEOUT_S = 30.0
RUNTIME_FRAME_TIMEOUT_S = 8.0


def save_frame(
    path,
    frame,
    factory,
    size,
    transform,
    target=None,
    destination=None,
):
    depth = frame.depth_mm
    if depth is None or int(np.count_nonzero(depth)) < 512:
        raise RuntimeError("当前帧没有足够的有效深度，禁止保存和抓取")
    # The parent may read immediately after publication.
    tmp = path.with_suffix(".tmp.npz")
    values = {
        "depth_mm": depth,
        "color_bgr": frame.color_bgr,
        "intrinsic": scale_intrinsics(
            factory, size, (depth.shape[1], depth.shape[0])
        ),
        "color_from_depth": transform,
    }
    # The preview already keeps YOLO loaded and its selected mask belongs to
    # this exact RGB-D frame.  Persist it so the 3-D geometry process does not
    # load and run the same network again after the operator presses Enter.
    if target is not None:
        values.update(
            {
                "selected_target_mask": target.mask.astype(np.uint8),
                "selected_target_class": np.asarray(target.class_name),
                "selected_target_score": np.asarray(target.score),
                "selected_target_bbox_xyxy": np.asarray(
                    target.bbox_xyxy, dtype=np.int32
                ),
            }
        )
    if destination is not None:
        values.update(
            {
                "destination_mask": destination.mask.astype(np.uint8),
                "destination_class": np.asarray(destination.class_name),
                "destination_score": np.asarray(destination.score),
                "destination_bbox_xyxy": np.asarray(
                    destination.bbox_xyxy, dtype=np.int32
                ),
            }
        )
    np.savez(tmp, **values)
    tmp.replace(path)


def locate_banana(detector, frame, destination_class=None):
    detections = detector.detect(frame.color_bgr)
    objects = [(d.class_name, d.bbox_xyxy, d.score) for d in detections]
    banana = detector.select(detections, "banana")
    destination = (
        detector.select(detections, destination_class)
        if destination_class
        else None
    )
    pixel = banana_grasp_pixel(banana.mask) if banana is not None and banana.mask.any() else None
    return objects, pixel, banana, destination


def draw_label(image, text, point):
    for color, thickness in (((0, 0, 0), 5), ((255, 255, 255), 2)):
        cv2.putText(image, text, point, cv2.FONT_HERSHEY_SIMPLEX, 1, color, thickness, cv2.LINE_AA)


def fullscreen_size(window):
    # Qt HighGUI can center a native-size image even inside a fullscreen window.
    x, y, w, h = cv2.getWindowImageRect(window)
    return screen_at(x + w // 2, y + h // 2)


def poll_terminal_action(stream=None):
    """Read one ready terminal line without blocking the camera loop."""
    stream = sys.stdin if stream is None else stream
    try:
        readable, _, _ = select.select([stream], [], [], 0)
    except (OSError, TypeError, ValueError):
        return None
    if not readable:
        return None
    line = stream.readline()
    if line == "":
        return "eof"
    value = line.strip().lower()
    if not value:
        return "confirm"
    if value in {"q", "esc"}:
        return "cancel"
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("serial")
    parser.add_argument(
        "--auto-confirm", action="store_true",
        help="观察位就绪且目标检测稳定后自动保存确认帧",
    )
    parser.add_argument(
        "--destination-class",
        help="同时要求识别该放置目标；确认帧会固化它的掩膜和深度",
    )
    args = parser.parse_args()
    cfg = yaml.safe_load((VISION / "graspnet/config/graspnet.yaml").read_text())
    camera_config, factory_path, _ = selected_camera_paths(cfg)
    factory, size, transform = load_factory(factory_path)
    window = "WIT RGB-D | Banana"
    directory = args.directory
    confirmed = False
    waiting_for_frame = time.monotonic()
    objects = []
    marker = None
    selected_at = 0.0
    fullscreen = False
    screen = None
    chosen_frame = None
    chosen_target = None
    chosen_destination = None
    terminal_confirmation_requested = False
    terminal_input_open = True
    source = open_camera(camera_config)
    exposure_override = cfg["banana_demo"].get("color_exposure")
    if exposure_override is not None:
        controls = source.settings.setdefault("color_controls", {})
        if source.settings.get("backend") == "realsense_d405":
            controls["exposure_us"] = int(exposure_override)
        else:
            controls["exposure"] = int(exposure_override)
    camera_ready = False
    observation_at = None
    with source as camera, ThreadPoolExecutor(1) as pool:
        # Model loading can briefly hold the Python runtime on its first CUDA
        # initialization.  Start the camera deadline only after the pipeline
        # is open, and give startup a separate allowance from runtime stalls.
        waiting_for_frame = time.monotonic()
        serial = camera.serial_number
        if serial != args.serial:
            raise ValueError(f"相机序列号 {serial} 与手眼标定不符")
        cv2.namedWindow(window, cv2.WINDOW_NORMAL | cv2.WINDOW_GUI_NORMAL)
        layout = split_view(right=False)
        if layout:
            left, top, width, height = layout
            cv2.resizeWindow(window, width, height)
            cv2.moveWindow(window, left, top)
        else:
            cv2.resizeWindow(window, 1280, 720)
        opts = argparse.Namespace(yolo_classes=None, target_class="banana", yolo_device="auto")
        loading = pool.submit(target_detector, opts, cfg)
        pending = None
        rate_since = time.monotonic()
        displayed = analysed = 0
        live_rate = yolo_rate = "--"
        while not (directory / "preview.stop").exists():
            # Only accept a new frame acquired after the arm has settled.
            observation_ready = (directory / "observation.ready").exists()
            frame = camera.read(200)
            color_valid = frame is not None and frame.color_bgr is not None
            valid = color_valid and frame.depth_mm is not None
            if color_valid:
                live = frame.color_bgr.copy()
                if valid or confirmed:
                    waiting_for_frame = time.monotonic()
                else:
                    draw_label(live, "Depth unavailable - waiting, grasp disabled", (20, 88))
                    cv2.imshow(window, live)
            # After publication only the live RGB stream matters.
            if valid or (confirmed and color_valid):
                if observation_at is None and observation_ready:
                    observation_at = waiting_for_frame
                # Draw on a display copy; confirmation saves the unmarked RGB-D pair.
                if not confirmed and loading.done():
                    detector = loading.result()
                    if pending is not None and pending.done():
                        (
                            objects,
                            marker,
                            selected_target,
                            selected_destination,
                        ) = pending.result()
                        if not camera_ready:
                            (directory / "camera.ready").touch()
                            camera_ready = True
                        analysed += 1
                        chosen_frame = processing if marker is not None else None
                        chosen_target = selected_target if marker is not None else None
                        chosen_destination = selected_destination
                        selected_at = processing_at
                        pending = None
                    if pending is None:
                        processing = frame
                        processing_at = time.monotonic()
                        pending = pool.submit(
                            locate_banana,
                            detector,
                            processing,
                            args.destination_class,
                        )
                # Locations come from the most recently analysed frame. Hide stale targets.
                recent = not confirmed and time.monotonic() - selected_at <= 1.5
                destination_ready = (
                    args.destination_class is None
                    or chosen_destination is not None
                )
                selectable = (
                    recent
                    and marker is not None
                    and destination_ready
                    and observation_at is not None
                    and selected_at >= observation_at
                )
                for name, (x1, y1, x2, y2), score in (objects if recent else ()):
                    color = (0, 220, 255) if name == "banana" else (0, 200, 0)
                    cv2.rectangle(live, (x1, y1), (x2, y2), color, 3)
                    draw_label(live, f"{name}  {score:.2f}", (x1, y1 - 10 if y1 >= 45 else y1 + 35))
                if selectable:
                    cv2.drawMarker(live, marker, (0, 0, 255), cv2.MARKER_CROSS, 32, 3)
                if confirmed:
                    label = "Live only | Q: close view | Stop: terminal Ctrl+C"
                elif observation_at is None:
                    label = "Preparing observation pose | Esc: cancel"
                else:
                    if selectable and args.destination_class:
                        label = (
                            f"Enter: pick banana -> {args.destination_class} | "
                            "Esc: cancel"
                        )
                    elif selectable:
                        label = "Enter: pick banana | Esc: cancel"
                    elif marker is not None and args.destination_class:
                        label = (
                            f"Looking for {args.destination_class} | Esc: cancel"
                        )
                    else:
                        label = "Looking for banana | Esc: cancel"
                displayed += 1
                now = time.monotonic()
                elapsed = now - rate_since
                if elapsed >= 1.0:
                    live_rate = f"{displayed / elapsed:.1f}"
                    yolo_rate = f"{analysed / elapsed:.1f}"
                    rate_since = now
                    displayed = analysed = 0
                rates = f"Live {live_rate} FPS"
                if not confirmed and loading.done():
                    rates += f"   YOLO {yolo_rate} Hz ({loading.result().device})"
                draw_label(live, rates, (20, 44))
                draw_label(live, label + " | F: fullscreen", (20, live.shape[0] - 24))
                if fullscreen and screen:
                    height, width = live.shape[:2]
                    scale = min(screen[0] / width, screen[1] / height)
                    if scale != 1:
                        live = cv2.resize(live, (round(width * scale), round(height * scale)))
                cv2.imshow(window, live)
            elif confirmed:
                # Never leave a stale image labelled "Live" on the screen.
                if time.monotonic() - waiting_for_frame > 0.5:
                    live.fill(0)
                    draw_label(live, "Waiting for RGB - terminal Ctrl+C to stop", (20, 60))
                    cv2.imshow(window, live)
            else:
                timeout_s = (
                    RUNTIME_FRAME_TIMEOUT_S
                    if camera_ready
                    else STARTUP_FRAME_TIMEOUT_S
                )
                if time.monotonic() - waiting_for_frame > timeout_s:
                    raise RuntimeError(
                        f"相机连续 {timeout_s:g} 秒没有返回完整 RGB-D 帧"
                    )
            key = cv2.waitKey(1) & 0xff
            if key in (27, ord("q")) or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                return 0
            if not confirmed and terminal_input_open:
                terminal_action = poll_terminal_action()
                if terminal_action == "confirm":
                    terminal_confirmation_requested = True
                    print(
                        "收到终端 Enter；等待香蕉框、红色准星和当前 RGB-D 帧有效。",
                        flush=True,
                    )
                elif terminal_action == "cancel":
                    return 0
                elif terminal_action == "eof":
                    terminal_input_open = False
            if key in (ord("f"), ord("F")):
                if not fullscreen:
                    screen = fullscreen_size(window)
                fullscreen = not fullscreen
                cv2.setWindowProperty(window, cv2.WND_PROP_FULLSCREEN,
                                      cv2.WINDOW_FULLSCREEN if fullscreen else cv2.WINDOW_NORMAL)
            if not confirmed and valid and (
                key in (10, 13)
                or args.auto_confirm
                or terminal_confirmation_requested
            ) and selectable:
                save_frame(
                    directory / "confirmed_rgbd.npz",
                    chosen_frame,
                    factory,
                    size,
                    transform,
                    chosen_target,
                    chosen_destination,
                )
                confirmed = True
                # No more detection requests or terminal reads during motion.
                # Drop the last YOLO inputs and outputs, including any mask.
                loading = detector = pending = processing = None
                chosen_frame = chosen_target = chosen_destination = None
                selected_target = selected_destination = None
                terminal_confirmation_requested = False
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    finally:
        cv2.destroyAllWindows()
