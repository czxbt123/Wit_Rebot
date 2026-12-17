import os
import sys
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    ExecuteProcess,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node


def _repository_root() -> Path:
    """Resolve the monorepo without assuming a developer-specific home path."""
    configured = os.environ.get("WIT_REBOT_ROOT")
    if configured:
        return Path(configured).expanduser().resolve()
    for candidate in Path(__file__).resolve().parents:
        if (candidate / "configs" / "active.yaml").is_file():
            return candidate
    raise RuntimeError(
        "无法定位 WIT_rebot 仓库；请从 python WIT_ros2/run.py gazebo 启动，"
        "或设置 WIT_REBOT_ROOT"
    )


def generate_launch_description():
    share = Path(get_package_share_directory("wit_gazebo"))
    xacro_file = share / "urdf" / "wit_gazebo.urdf.xacro"
    world = share / "worlds" / "empty.sdf"
    controllers = share / "config" / "controllers.yaml"
    description = Command(
        [
            "xacro ",
            str(xacro_file),
            " controllers_file:=",
            str(controllers),
            " use_mesh_collisions:=",
            LaunchConfiguration("use_mesh_collisions"),
            " with_camera:=",
            LaunchConfiguration("with_camera"),
            # J2/J3 zero is the exact physical lower stop. DART can remain
            # numerically pinned there after a home trajectory, so only the
            # Gazebo physics model gets 0.02 rad of solver headroom.
            " joint2_lower:=-0.02 joint3_lower:=-0.02",
        ]
    )

    simulator_guard = (
        Path(get_package_prefix("wit_runtime_ros2_control"))
        / "lib"
        / "wit_runtime_ros2_control"
        / "guarded_simulator"
    )
    gazebo = ExecuteProcess(
        cmd=[
            str(simulator_guard),
            "--runtime-host",
            "127.0.0.1",
            "--runtime-port",
            LaunchConfiguration("runtime_port"),
            "--shutdown-grace",
            "50",
            "--",
            "ros2",
            "launch",
            "ros_gz_sim",
            "gz_sim.launch.py",
            [
                "gz_args:=-r ",
                LaunchConfiguration("server_only"),
                " -v 3 ",
                str(world),
            ],
        ],
        output="screen",
        sigterm_timeout="55",
    )
    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace="gazebo_backend",
        output="screen",
        parameters=[{"robot_description": description, "use_sim_time": True}],
        # Keep the simulator's clock-stamped TF tree private.  The public TF
        # tree is produced from witd feedback using wall time; publishing both
        # trees on /tf makes MoveIt reject Gazebo transforms as TF_OLD_DATA.
        remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
    )
    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-name",
            "wit_rebot_ht",
            "-topic",
            "/gazebo_backend/robot_description",
            "-z",
            "0.0",
        ],
    )
    # One spawner loads controllers sequentially. Launching three spawners at
    # once races the controller-manager services while Gazebo is still
    # configuring the hardware interface.
    spawner = Node(
        package="controller_manager",
        executable="spawner",
        output="screen",
        arguments=[
            "joint_state_broadcaster",
            "sim_motor_controller",
            "sim_gripper_controller",
            "--controller-manager",
            "/gazebo_backend/controller_manager",
            "--controller-manager-timeout",
            "60",
        ],
    )
    # The bridge is part of witd's transport path.  Keep it outside launch's
    # first SIGINT wave so ros2_control can still request EXIT-home before the
    # Gazebo backend is torn down.
    bridge = ExecuteProcess(
        cmd=[
            str(simulator_guard),
            "--runtime-host",
            "127.0.0.1",
            "--runtime-port",
            LaunchConfiguration("runtime_port"),
            "--shutdown-grace",
            "50",
            "--",
            "ros2",
            "run",
            "wit_gazebo",
            "motor_bridge",
            "--ros-args",
            "-p",
            "host:=127.0.0.1",
            "-p",
            ["port:=", LaunchConfiguration("simulator_port")],
            "-p",
            "product_id:=wit_rebot_ht_v1",
            "-p",
            "control_rate_hz:=200.0",
            "-p",
            "use_sim_time:=false",
        ],
        output="screen",
        sigterm_timeout="55",
    )
    wait_and_exec = (
        Path(get_package_prefix("wit_runtime_ros2_control"))
        / "lib"
        / "wit_runtime_ros2_control"
        / "wait_for_simulator"
    )
    witd = ExecuteProcess(
        cmd=[
            str(wait_and_exec),
            "--host",
            "127.0.0.1",
            "--port",
            LaunchConfiguration("simulator_port"),
            "--timeout",
            "60",
            "--shutdown-grace",
            "50",
            "--",
            LaunchConfiguration("witd_executable"),
            "--serve",
            "--simulator",
            ["gazebo@127.0.0.1:", LaunchConfiguration("simulator_port")],
            "--rpc-port",
            LaunchConfiguration("runtime_port"),
            "--rate-hz",
            "200",
        ],
        output="screen",
        sigterm_timeout="55",
        condition=IfCondition(LaunchConfiguration("start_witd")),
    )
    repository_root = _repository_root()
    sys.path.insert(0, str(repository_root))
    from WIT_commissioning.common.witd_launcher import deployment_executable
    default_witd = deployment_executable("WIT_REBOT_HT_V1")
    monitor = Node(
        package="wit_runtime_ros2_control",
        executable="simulator_state_publisher",
        output="screen",
        parameters=[
            {
                "host": "127.0.0.1",
                "port": LaunchConfiguration("simulator_port"),
                "product_id": "wit_rebot_ht_v1",
                "backend_name": "gazebo",
                "poll_rate_hz": 50.0,
            }
        ],
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_mesh_collisions", default_value="false"),
            DeclareLaunchArgument("with_camera", default_value="true"),
            DeclareLaunchArgument(
                "server_only",
                default_value="",
                description="Set to -s for headless Gazebo server mode",
            ),
            DeclareLaunchArgument("simulator_port", default_value="9766"),
            DeclareLaunchArgument("runtime_port", default_value="8765"),
            DeclareLaunchArgument("start_witd", default_value="true"),
            DeclareLaunchArgument("witd_executable", default_value=str(default_witd)),
            AppendEnvironmentVariable(
                "IGN_GAZEBO_RESOURCE_PATH",
                str(Path(get_package_share_directory("wit_description_ros")).parent),
            ),
            AppendEnvironmentVariable(
                "IGN_GAZEBO_RESOURCE_PATH",
                str(share / "media"),
            ),
            gazebo,
            rsp,
            # The bridge may start before joint_states exist; it waits without
            # exposing the simulator socket. Starting it immediately lets the
            # startup brake command reach the controller as soon as it loads.
            bridge,
            monitor,
            witd,
            TimerAction(period=0.5, actions=[spawn]),
            TimerAction(period=1.0, actions=[spawner]),
        ]
    )
