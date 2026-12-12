from pathlib import Path
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import AndSubstitution, EqualsSubstitution, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    root = Path(get_package_share_directory("openmower_simulation"))
    backend = LaunchConfiguration("plant_backend")
    gazebo = EqualsSubstitution(backend, "gazebo")
    physics = IfCondition(gazebo)
    gui = IfCondition(AndSubstitution(gazebo, LaunchConfiguration("gazebo_gui")))
    gz_env = {"GZ_IP": os.environ.get("GZ_IP", "127.0.0.1")}
    dock = ("dock_x", "dock_y", "dock_yaw")
    return LaunchDescription(
        [
            DeclareLaunchArgument("plant_backend", default_value="fast", choices=["fast", "gazebo"]),
            DeclareLaunchArgument(
                "gazebo_gui", default_value="false", choices=["true", "false"],
                description="Open the live Gazebo yard view when plant_backend is gazebo.",
            ),
            DeclareLaunchArgument("gazebo_world", default_value=str(root / "worlds/mower_yard.sdf")),
            DeclareLaunchArgument("bind_ip", default_value="127.0.0.1"),
            DeclareLaunchArgument("serial_firmware", default_value="false", choices=["true", "false"]),
            *[DeclareLaunchArgument(key, default_value="0.0") for key in dock],
            ExecuteProcess(
                cmd=["gz", "sim", "-s", "-r", "-v", "1", LaunchConfiguration("gazebo_world")],
                condition=physics,
                additional_env=gz_env,
            ),
            ExecuteProcess(
                cmd=["gz", "sim", "-g", "-v", "1"],
                condition=gui,
                additional_env=gz_env,
            ),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="simulation_gz_bridge",
                parameters=[{"config_file": str(root / "config/gazebo_bridge.yaml")}],
                condition=physics,
                additional_env=gz_env,
            ),
            Node(
                package="ros_gz_bridge", executable="parameter_bridge", name="simulation_placement_bridge",
                arguments=["/world/mower_yard/set_pose@ros_gz_interfaces/srv/SetEntityPose"],
                condition=physics, additional_env=gz_env,
            ),
            Node(
                package="openmower_simulation",
                executable="wire_emulator",
                condition=UnlessCondition(LaunchConfiguration("serial_firmware")),
                output="screen",
                parameters=[
                    {"plant_backend": backend, "bind_ip": LaunchConfiguration("bind_ip")},
                    {key: ParameterValue(LaunchConfiguration(key), value_type=float) for key in dock},
                ],
            ),
        ]
    )
