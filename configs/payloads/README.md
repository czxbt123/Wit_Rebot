# Tool and payload profiles

Each file describes one rigid load attached to a named URDF frame. Mass is in
kg, center of mass in m and inertia in kg*m^2 about the payload center of mass.

These values are model inputs, not controller gains. Select one file with the
`payload` field in `configs/active.yaml`; the Python commissioning launchers
pass it to `witd`, which augments the Pinocchio gravity model in memory.
Changing a file does not write motor Flash. Measure a new tool or grasped
object before using its profile for gravity or inverse-dynamics feedforward.

`empty_tool.yaml` is the explicit no-extra-load profile. The base URDF already
contains the links and inertias physically defined in the robot description,
so do not add the same gripper or camera twice.
