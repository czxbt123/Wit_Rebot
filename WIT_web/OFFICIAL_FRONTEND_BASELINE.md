# Panthera-HT Host frontend baseline

The Motion Studio frontend is synchronized against the official
[`HighTorque-Robotics/Panthera-HT_Host`](https://github.com/HighTorque-Robotics/Panthera-HT_Host)
`main` commit `b0ef69d03de38110431f944d7d68715ff8f732fa`.

The official model graph and measurement controller are used directly. The
following integration boundaries intentionally remain local:

- FastAPI application, launchers and packaging;
- ROS session, enable, authorization and motion safety APIs;
- `WIT_description/urdf/Wit_Rebot_HT.urdf` and its meshes;
- Motion Studio teaching, collision and status-log extensions.

The official Flask/Socket.IO backend is not copied because it opens the robot
SDK directly and runs a control loop. The browser continues to load the local
canonical model from `/api/robot_description.urdf`.
