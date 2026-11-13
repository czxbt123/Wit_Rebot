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

The legacy SDK reports zero color intrinsics. Therefore color-intrinsic
calibration must be completed before collecting hand-eye samples.
