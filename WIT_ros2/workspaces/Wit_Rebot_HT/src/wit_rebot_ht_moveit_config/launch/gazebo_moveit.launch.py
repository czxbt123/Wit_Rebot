"""Start the Gazebo backend, witd and the existing runtime MoveIt stack."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    gazebo_launch = PythonLaunchDescriptionSource(
        get_package_share_directory("wit_gazebo") + "/launch/simulation.launch.py"
    )
    runtime_launch = PythonLaunchDescriptionSource(
        get_package_share_directory("wit_rebot_ht_moveit_config")
        + "/launch/witd_moveit.launch.py"
    )
    runtime_port = LaunchConfiguration("runtime_port")
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_rviz", default_value="true"),
            DeclareLaunchArgument("use_mesh_collisions", default_value="false"),
            DeclareLaunchArgument("with_camera", default_value="true"),
            DeclareLaunchArgument("server_only", default_value=""),
            DeclareLaunchArgument("simulator_port", default_value="9766"),
            DeclareLaunchArgument("runtime_port", default_value="8765"),
            DeclareLaunchArgument("velocity_limit", default_value="0.5"),
            DeclareLaunchArgument("gripper_velocity_limit", default_value="1.0"),
            DeclareLaunchArgument("safe_home_velocity_limit", default_value="0.3"),
            IncludeLaunchDescription(
                gazebo_launch,
                launch_arguments={
                    "use_mesh_collisions": LaunchConfiguration("use_mesh_collisions"),
                    "with_camera": LaunchConfiguration("with_camera"),
                    "server_only": LaunchConfiguration("server_only"),
                    "simulator_port": LaunchConfiguration("simulator_port"),
                    "runtime_port": runtime_port,
                    "start_witd": "true",
                }.items(),
            ),
            # The backend exposes witd after Gazebo publishes its first joint
            # state. Delay the ROS 2 hardware frontend only long enough for
            # that handshake; _require_witd performs the authoritative wait.
            TimerAction(
                period=4.0,
                actions=[
                    IncludeLaunchDescription(
                        runtime_launch,
                        launch_arguments={
                            "use_rviz": LaunchConfiguration("use_rviz"),
                            "runtime_backend": "gazebo",
                            "runtime_port": runtime_port,
                            "runtime_wait_timeout": "60.0",
                            "controller_config": "runtime_ros2_controllers_gazebo.yaml",
                            "velocity_limit": LaunchConfiguration("velocity_limit"),
                            "gripper_velocity_limit": LaunchConfiguration(
                                "gripper_velocity_limit"
                            ),
                            "safe_home_velocity_limit": LaunchConfiguration(
                                "safe_home_velocity_limit"
                            ),
                        }.items(),
                    )
                ],
            ),
        ]
    )
