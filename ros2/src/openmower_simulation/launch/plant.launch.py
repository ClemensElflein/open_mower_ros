from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    root = Path(get_package_share_directory("openmower_simulation"))
    backend = LaunchConfiguration("plant_backend")
    physics = IfCondition(PythonExpression(["'", backend, "' == 'gazebo'"]))
    return LaunchDescription(
        [
            DeclareLaunchArgument("plant_backend", default_value="fast", choices=["fast", "gazebo"]),
            DeclareLaunchArgument("bind_ip", default_value="127.0.0.1"),
            ExecuteProcess(
                cmd=["gz", "sim", "-s", "-r", "-v", "1", str(root / "worlds/mower_yard.sdf")],
                condition=physics,
            ),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="simulation_gz_bridge",
                parameters=[{"config_file": str(root / "config/gazebo_bridge.yaml")}],
                condition=physics,
            ),
            Node(
                package="openmower_simulation",
                executable="wire_emulator",
                output="screen",
                parameters=[{"plant_backend": backend, "bind_ip": LaunchConfiguration("bind_ip")}],
            ),
        ]
    )
