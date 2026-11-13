# Gemini Pro Plus camera backend

This directory is self-contained for the legacy Orbbec Gemini Pro Plus/Gemini
OEM camera detected as depth PID `2bc5:0614` and RGB PID `2bc5:0511`.
It intentionally uses Orbbec SDK v1, not v2.

## Layout

- `env/`: local Python 3.10 environment.
- `vendor/`: pinned Orbbec SDK and Python binding sources.
- `config/camera.yaml`: initial RGB-D profile.
- `src/`: WIT camera adapter.
- `tools/`: enumeration, preview, stability, calibration and RGB-D checks.
- `calibration/`: this camera's board definition and generated calibration results.
- `udev/`: camera-specific Linux permissions.
- `records/`: detected device metadata and test output.

## One-time USB permission setup

The SDK requires read/write access to the depth USB interface. Run:

```bash
cd /home/baitian/WIT_rebot
sudo WIT_vision/camera/geminiproplus/install_udev.sh
```

Reconnect the camera after installation. Do not run capture programs with
`sudo`.

## Commands

```bash
cd /home/baitian/WIT_rebot/WIT_vision/camera/geminiproplus

./run.sh tools/device_info.py
./run.sh tools/rgbd_preview.py --view rgbd
./run.sh tools/rgbd_preview.py --view color
./run.sh tools/rgbd_preview.py --view depth
./run.sh tools/stream_stability.py --seconds 10
./run.sh tools/pointcloud_test.py
```

The `rgbd` mode opens separate native-resolution color and depth windows, so
neither stream is resized to match the other. Press `Q` or `Esc` to close.

## Verified hardware

Verified on this workstation with:

- Device: `SV1301S_U3` (`2bc5:0614` depth, `2bc5:0511` color)
- Connection: USB 3.0, 5000 Mbit/s depth branch
- Firmware: `RD3018`
- Runtime SDK: Orbbec SDK v1.10.16
- Color: MJPG 1280x720 at 30 FPS
- Depth: Y11 640x400 at 30 FPS

This legacy Gemini does not support the SDK frame-sync switch, so the backend
captures both streams without hardware frame sync. A 10-second test delivered
both streams with zero capture timeouts. The complete detected profiles and
latest test statistics are saved under `records/`.

## ChArUco and Eye-in-Hand calibration

This camera is mounted on the gripper, so the supported layout is
Eye-in-Hand. Calibration tools read robot feedback through `witd`; they never
enable or command an axis.

First verify the physical board's dictionary, square count and dimensions in
`calibration/board.yaml`. The current CC200-15-11.25 values were inferred from
product images and deliberately remain `confirmed: false`. Do not change it to
`true` until the seller confirms the dictionary/layout or a high-resolution
detection test verifies it.

Run the workflow in this order:

```bash
cd /home/baitian/WIT_rebot/WIT_vision/camera/geminiproplus

# 1. Save SDK depth intrinsics and depth-to-color factory extrinsics.
./run.sh tools/export_factory_calibration.py

# 2. After board.yaml is confirmed, collect 15-25 diverse color views.
./run.sh tools/intrinsics_capture.py
./run.sh tools/intrinsics_solve.py

# 3. Confirm live pose detection with the solved color intrinsics.
./run.sh tools/charuco_preview.py

# 4. Start witd separately, fix the board rigidly to the table, then move the
#    arm manually/safely to 20-30 diverse, stationary poses. Press C once at
#    each pose. The collector only sends HELLO and SNAPSHOT.
./run.sh tools/hand_eye_capture.py
./run.sh tools/hand_eye_solve.py
./run.sh tools/hand_eye_validate.py

# 5. Visually check factory depth-to-color registration.
./run.sh tools/rgbd_registration_test.py
```

Keep the board stationary for the entire hand-eye dataset. Use large and
diverse wrist rotations rather than collecting many nearly identical poses.
Generated results are `calibration/intrinsics.yaml`,
`calibration/factory_rgbd.yaml`, and `calibration/hand_eye.yaml`; raw datasets
stay under `records/calibration/` and are ignored by Git.

Run the reusable algorithm tests after changing calibration or transform code:

```bash
cd /home/baitian/WIT_rebot
PYTHONPATH=WIT_vision:WIT_pinocchio \
  WIT_vision/camera/geminiproplus/env/bin/python \
  -m unittest discover -s WIT_vision/tests -v
```

## USB check

```bash
lsusb -t
```

The depth PID `0614` must be under a `5000M` or faster branch for USB 3.x.
The separate RGB UVC interface may remain on the companion `480M` branch.

## Boundaries

This backend owns camera capture and camera-specific calibration data. Shared
calibration/geometry algorithms live in `WIT_vision/wit_vision/`. It does not
open USB2CAN, command the robot, or update camera firmware. Hand-eye pose
capture is read-only and accepts only local `HELLO`/`SNAPSHOT` RPC requests.
