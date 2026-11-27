from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    config_file = PathJoinSubstitution(
        [
            FindPackageShare("rebotarm_moveit_demos"),
            "config",
            "cartesian_path_test.yaml",
        ]
    )
    return LaunchDescription(
        [
            Node(
                package="rebotarm_moveit_demos",
                executable="cartesian_path_test",
                name="cartesian_path_test",
                output="screen",
                parameters=[config_file],
            )
        ]
    )
