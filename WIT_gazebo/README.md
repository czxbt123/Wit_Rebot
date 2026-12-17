# WIT Gazebo backend

从仓库根目录运行 `./Wit_Rebot_setup.sh gazebo`，可加 `--check` 仅检查环境。参见[修改记录](CHANGELOG.md)。

Gazebo Sim is a physics backend of `witd`; it is not a second robot-control
stack.  The production path is:

```text
MoveIt / demo / ROS 2
        -> wit_runtime_ros2_control
        -> WIT_RPC -> witd
        -> WIT_SIMULATOR/1
        -> wit_gazebo motor bridge
        -> gz_ros2_control -> Gazebo Sim
```

The Panthera-HT Gazebo material and friction settings were adapted from the
official HighTorque ROS 2 repository.  See `vendor/HighTorque/SOURCE.md` and
the accompanying MIT license.  The canonical geometry, joint limits and TCP
still come from `WIT_description`; no second robot model is maintained here.

The shared world also contains the task table map, three visual destination
zones and the WIT brand wall used by Isaac Sim.  The wall and map overlays are
visual-only, while the table keeps its physical collision.  The palette is
WIT blue `#216BB3`, navy `#0E1318` and industrial white `#F5F7FA`; yellow and
green remain reserved for task targets and state feedback.

## Ubuntu 22.04 / ROS 2 Humble

```bash
sudo apt-get install ros-humble-ros-gz-sim ros-humble-gz-ros2-control \
  ros-humble-ros2-control ros-humble-ros2-controllers \
  ros-humble-xacro ros-humble-robot-state-publisher

cd "$(git rev-parse --show-toplevel)"
./WIT_gazebo/tools/build_ros2.sh
source WIT_ros2/workspaces/common/install/setup.bash
source WIT_gazebo/ros2_ws/install/setup.bash
source WIT_ros2/workspaces/Wit_Rebot_HT/install/setup.bash
ros2 launch wit_rebot_ht_moveit_config gazebo_moveit.launch.py
```

`gazebo_moveit.launch.py` starts Gazebo, the seven-motor bridge, `witd` and
the existing runtime MoveIt stack.  `wit_gazebo/simulation.launch.py` remains
available when only the physics backend is needed.  Default local ports are
Gazebo `9766` and WIT_RPC `8765`.
Gazebo's controller manager, robot description and joint-state topics live
under `/gazebo_backend`; the public `/joint_states` remains owned by the
ROS 2 runtime bridge so MoveIt never receives two competing state streams.

## Simulation-only numerical settings

The real robot and MoveIt retain the canonical joint limits and trajectory
tolerances.  Gazebo alone receives a `-0.02 rad` numerical lower-limit margin
on J2/J3, so returning exactly to the model zero does not pin the physics
solver against a hard stop.  The integrated launch also selects
`runtime_ros2_controllers_gazebo.yaml`, whose path tolerance is slightly wider
than the real-hardware controller.  Neither setting is used by `witd` when it
owns the physical CAN adapter.

## Regression tests

```bash
cd "$(git rev-parse --show-toplevel)"
/usr/bin/python3 -m pytest WIT_gazebo/tests WIT_ros2/tests -q
ctest --test-dir build/wit-rebot-ht-check --output-on-failure
```

The live integration check should run the heart demo twice from the returned
home pose, followed by the sine and WIT text demos.  This catches the former
J2/J3 zero-limit lock as well as duplicate `/tf` publishers.
