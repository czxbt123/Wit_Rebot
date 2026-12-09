#!/usr/bin/env python3
"""Emit length-prefixed JPEG frames from a Gemini color interface.

The normal path owns only the RGB UVC node.  ``--backend sdk`` is the recovery
path for Gemini firmware that leaves the USB3/OpenNI device online while its
separate UVC node is temporarily absent.  Neither path opens robot transport.
"""

from __future__ import annotations

import argparse
import os
import signal
import struct
import sys

import cv2


running = True


def stop(*_args) -> None:
    global running
    running = False


def emit(output, frame, quality: int) -> None:
    encoded, jpeg = cv2.imencode(
        ".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, quality]
    )
    if not encoded:
        return
    payload = jpeg.tobytes()
    output.write(struct.pack("!I", len(payload)))
    output.write(payload)
    output.flush()


def run_uvc(args) -> int:
    if not args.device:
        raise ValueError("--device is required for the UVC backend")
    capture = cv2.VideoCapture(args.device, cv2.CAP_V4L2)
    if not capture.isOpened():
        print(
            f"cannot open Gemini color device: {args.device}",
            file=sys.stderr,
            flush=True,
        )
        return 2
    capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    capture.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    capture.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    capture.set(cv2.CAP_PROP_FPS, args.fps)
    capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    output = sys.stdout.buffer
    failures = 0
    try:
        while running:
            ok, frame = capture.read()
            if not ok or frame is None:
                failures += 1
                if failures >= 30:
                    print(
                        "Gemini color capture stopped returning frames",
                        file=sys.stderr,
                        flush=True,
                    )
                    return 3
                continue
            failures = 0
            emit(output, frame, args.quality)
    except BrokenPipeError:
        return 0
    finally:
        capture.release()
    return 0


def run_sdk(args) -> int:
    # libobsensor writes its native diagnostics to process stdout.  Preserve a
    # duplicate of the original stdout pipe for the binary frame protocol, then
    # redirect fd 1 itself to stderr before importing/creating SDK objects.
    # Otherwise the first "[time][info]" bytes are parsed by the Web backend as
    # a frame length and the preview blocks forever.
    output = os.fdopen(os.dup(sys.stdout.fileno()), "wb", buffering=0)
    os.dup2(sys.stderr.fileno(), sys.stdout.fileno())

    # These imports are intentionally local.  The lightweight UVC path runs
    # with system Python, while the backend launches this recovery path through
    # Wit_Rebot_run.sh, which provides pyorbbecsdk and the camera adapter.
    from camera import _color_to_bgr
    from pyorbbecsdk import Config, OBError, OBFormat, OBSensorType, Pipeline

    pipeline = Pipeline()
    profiles = pipeline.get_stream_profile_list(OBSensorType.COLOR_SENSOR)
    try:
        profile = profiles.get_video_stream_profile(
            args.width, args.height, OBFormat.MJPG, args.fps
        )
    except OBError:
        profile = profiles.get_default_video_stream_profile()
    config = Config()
    config.enable_stream(profile)
    failures = 0
    try:
        pipeline.start(config)
        while running:
            frames = pipeline.wait_for_frames(1000)
            color = frames.get_color_frame() if frames is not None else None
            frame = _color_to_bgr(color) if color is not None else None
            if frame is None:
                failures += 1
                if failures >= 10:
                    print(
                        "Gemini SDK color capture stopped returning frames",
                        file=sys.stderr,
                        flush=True,
                    )
                    return 4
                continue
            failures = 0
            emit(output, frame, args.quality)
    except BrokenPipeError:
        return 0
    finally:
        pipeline.stop()
        output.close()
    return 0


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--backend", choices=("uvc", "sdk"), default="uvc")
    parser.add_argument("--device")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--quality", type=int, default=82)
    args = parser.parse_args()

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    return run_sdk(args) if args.backend == "sdk" else run_uvc(args)


if __name__ == "__main__":
    raise SystemExit(main())
