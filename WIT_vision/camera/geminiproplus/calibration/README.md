# Eye-in-Hand calibration

This directory contains only Gemini Pro Plus-specific board facts and results.
Reusable ChArUco, transform and hand-eye algorithms live under
`WIT_vision/wit_vision/`.

The camera is mounted on the gripper, so every sample records:

- `base_from_gripper`: WIT Pinocchio FK from a read-only `witd` snapshot.
- `camera_from_target`: ChArUco PnP from the color image.

The solved result is `gripper_from_camera`. The board must remain rigidly fixed
to the table for the entire dataset, and the arm must be stationary for every
capture.

Automatic gravity-mode collection requires 3 s of continuous stability. It
rejects cumulative joint drift across that complete interval, not only motion
between two adjacent snapshots. For unattended multi-pose calibration, use a
position-controlled trajectory and dwell at each pose; gravity compensation is
intended for hand-guiding and is not a precision endpoint controller.

This camera's factory table contains color intrinsics only for the 640x480
baseline profile. The legacy SDK reports no matched factory color parameters
for 1280x720 or 1920x1080. See `factory_color_intrinsics.yaml` for the direct
factory values and the separately labelled 1280x720 derived values. Validate
the derived profile with the ChArUco board before using it for hand-eye PnP.
