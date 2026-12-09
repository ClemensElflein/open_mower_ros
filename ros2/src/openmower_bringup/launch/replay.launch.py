from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from openmower_bringup.recording import playback_command


def start(context):
    config = Path(get_package_share_directory("openmower_bringup")) / "config" / "replay.rviz"
    return [
        ExecuteProcess(cmd=playback_command(LaunchConfiguration("bag").perform(context)), output="screen"),
        Node(package="rviz2", executable="rviz2", name="openmower_replay_view", arguments=["-d", str(config)],
             parameters=[{"use_sim_time": True}],
             remappings=[(name, f"/replay{name}") for name in ("/tf", "/tf_static", "/clock")],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("bag", description="Path to a local ROS 2 recording"),
        DeclareLaunchArgument("rviz", default_value="false", choices=["true", "false"]),
        OpaqueFunction(function=start),
    ])
