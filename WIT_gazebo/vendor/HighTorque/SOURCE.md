# HighTorque source record

- Repository: https://github.com/HighTorque-Robotics/Panthera-HT_ROS2
- Branch: `humble`
- Commit: `de885c522dc74484e9084290345842fe1650963b`
- Retrieved: 2026-12-06
- Relevant upstream package: `src/panthera_gazebo`
- License: MIT; see `LICENSE`

The WIT package uses the upstream Gazebo material/friction values, fixed-world
arrangement and `gz_ros2_control` integration as a reference.  It intentionally
replaces the upstream direct position-controller architecture with a local
motor bridge so Gazebo follows the same `ROS 2 -> witd -> backend` path as the
real robot, MuJoCo and Isaac Sim.
