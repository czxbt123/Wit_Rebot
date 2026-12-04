"""只显示ReBot机械臂达妙电机版本的机器人描述，不连接硬件。"""

from launch import LaunchDescription
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bringup_share = FindPackageShare("rebotarm_bringup")
    description_share = FindPackageShare("wit_description_ros")
    urdf_file = PathJoinSubstitution(
        [description_share, "urdf", "Wit_Rebot_DM.urdf"]
    )
    compatibility_filter = PathJoinSubstitution(
        [bringup_share, "launch", "rviz_urdf_compat.py"]
    )
    robot_description = ParameterValue(
        Command(["python3 ", compatibility_filter, " ", urdf_file]),
        value_type=str,
    )
    rviz_config = PathJoinSubstitution([bringup_share, "rviz", "Wit_Rebot_DM.rviz"])
    return LaunchDescription(
        [
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[{"robot_description": robot_description}],
                output="screen",
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", rviz_config],
                output="screen",
            ),
        ]
    )
