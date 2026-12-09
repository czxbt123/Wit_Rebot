# Tool and payload profiles

Each file describes one rigid load attached to a named URDF frame. Mass is in
kg, center of mass in m and inertia in kg*m^2 about the payload center of mass.

The Python commissioning launchers pass the selected profile to `witd`,
which augments the Pinocchio gravity model in memory. For HT, select the
camera in `WIT_description/urdf/Wit_Rebot_HT_accessories.yaml`.
Other products use the `payload` field in `configs/active.yaml`.
Changing a file does not write motor Flash. Measure a new tool or grasped
object before using its profile for gravity or inverse-dynamics feedforward.

`empty_tool.yaml` is the explicit no-extra-load profile. The base URDF already
contains the links and inertias physically defined in the robot description,
so do not add the same gripper or camera twice.
