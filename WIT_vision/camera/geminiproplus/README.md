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
- `vendor/OrbbecViewer/`: local OrbbecViewer installation (ignored by Git).
- `calibration/`: this camera's board definition and generated calibration results.
- `udev/`: camera-specific Linux permissions.
- `records/`: detected device metadata and test output.

## One-time USB permission setup

The SDK requires read/write access to the depth USB interface. Run:

```bash
cd "$(git rev-parse --show-toplevel)"
sudo WIT_vision/camera/geminiproplus/Wit_Rebot_install_udev.sh
```

Reconnect the camera after installation. Do not run capture programs with
`sudo`.

## Commands

```bash
cd "$(git rev-parse --show-toplevel)/WIT_vision/camera/geminiproplus"

./Wit_Rebot_run.sh tools/Wit_Rebot_device_info.py
./Wit_Rebot_run.sh tools/Wit_Rebot_rgbd_preview.py --view rgbd
./Wit_Rebot_run.sh tools/Wit_Rebot_rgbd_preview.py --view color
./Wit_Rebot_run.sh tools/Wit_Rebot_rgbd_preview.py --view depth
./Wit_Rebot_run.sh tools/Wit_Rebot_stream_stability.py --seconds 10
./Wit_Rebot_run.sh tools/Wit_Rebot_pointcloud_test.py
```

The locally installed Linux OrbbecViewer can be opened with:

```bash
./Wit_Rebot_launch_orbbec_viewer.sh
```

The viewer is intended for stream inspection and reading device parameters.
Do not use its firmware upgrade/flash functions unless the firmware package is
explicitly verified for this camera PID and hardware revision.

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
`calibration/board.yaml`. The CC200-15-11.25 board is confirmed as a 12x9
ChArUco board using `DICT_5X5_1000`, with 15 mm squares and 11.25 mm markers.

Run the workflow in this order:

```bash
cd "$(git rev-parse --show-toplevel)/WIT_vision/camera/geminiproplus"

# 1. Save SDK depth intrinsics and depth-to-color factory extrinsics.
./Wit_Rebot_run.sh tools/Wit_Rebot_export_factory_calibration.py

# 2. After board.yaml is confirmed, collect diverse color views. Automatic
#    mode waits for a sharp, stationary and sufficiently different view, then
#    stops after 30 accepted samples. Manual C-to-capture mode remains valid.
./Wit_Rebot_run.sh tools/Wit_Rebot_intrinsics_capture.py --auto --target-count 30
# ./Wit_Rebot_run.sh tools/Wit_Rebot_intrinsics_capture.py
./Wit_Rebot_run.sh tools/Wit_Rebot_intrinsics_solve.py --maximum-view-rms 0.8

# 3. Confirm live pose detection with the solved color intrinsics.
./Wit_Rebot_run.sh tools/Wit_Rebot_charuco_preview.py

# 4. Fix the board rigidly to the table. In another terminal start the
#    commissioning gravity console; its witd exposes a HELLO/SNAPSHOT-only
#    localhost endpoint. Move the arm, release it, and wait: automatic mode
#    records exactly one sample after each distinct pose settles.
./Wit_Rebot_run.sh tools/Wit_Rebot_hand_eye_capture.py --auto --target-count 25
./Wit_Rebot_run.sh tools/Wit_Rebot_hand_eye_solve.py
./Wit_Rebot_run.sh tools/Wit_Rebot_hand_eye_validate.py

# 5. Visually check factory depth-to-color registration.
./Wit_Rebot_run.sh tools/Wit_Rebot_rgbd_registration_test.py
```

Keep the board stationary for the entire hand-eye dataset. Use large and
diverse wrist rotations rather than collecting many nearly identical poses.
Automatic capture requires the gravity runtime to be `active`, requires a
continuous 3 s stationary window, and re-arms only after the arm moves again.
Both adjacent-snapshot motion and cumulative drift across the full window are
checked, so a slowly settling J4 cannot be accepted as stationary. A final
0.5 s pose-pair check is performed immediately before saving. The gravity RPC
is read-only; the collector sends only `HELLO` and `SNAPSHOT` and never
commands a motor. Manual `C` capture remains available without `--auto`.
Generated results are `calibration/intrinsics.yaml`,
`calibration/factory_rgbd.yaml`, and `calibration/hand_eye.yaml`; raw datasets
stay under `records/calibration/` and are ignored by Git.

When moving the same camera to a different robot, keep the camera intrinsics
but collect a new hand-eye dataset and solve to a robot-specific candidate
file before replacing the active result. For Panthera-HT:

```bash
DATASET=records/calibration/hand_eye_panthera_ht_20261125
RESULT=calibration/Wit_Rebot_HT_hand_eye.yaml

./Wit_Rebot_run.sh tools/Wit_Rebot_hand_eye_capture.py --auto --target-count 25 --output "$DATASET"
./Wit_Rebot_run.sh tools/Wit_Rebot_hand_eye_solve.py --manifest "$DATASET/dataset.json" --output "$RESULT"
./Wit_Rebot_run.sh tools/Wit_Rebot_hand_eye_validate.py --result "$RESULT"
```

Run the reusable algorithm tests after changing calibration or transform code:

```bash
cd "$(git rev-parse --show-toplevel)"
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
