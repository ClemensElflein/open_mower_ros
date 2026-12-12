"""Run independent robot_localization filters with the reference sensor frontend."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def components(*indices):
    """Build a 15-element robot_localization mask for the selected state indices."""
    return [index in indices for index in range(15)]


def generate_launch_description():
    """Run local and global comparison EKFs without publishing competing TF transforms."""
    shared = {
        "frequency": 25.0,
        "two_d_mode": True,
        "publish_tf": False,
        "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
        "map_frame": "map",
        "odom_frame": "odom",
        "base_link_frame": "base_link",
    }
    local = dict(
        shared,
        world_frame="odom",
        odom0="odom",
        odom0_config=components(6),
        imu0="hardware/imu",
        imu0_config=components(11),
    )
    global_filter = dict(
        shared,
        world_frame="map",
        odom0="localization/comparison/odometry",
        odom0_config=components(6, 11),
        pose0="localization/comparison/gnss_position",
        pose0_config=components(0, 1),
        pose0_rejection_threshold=5.0,
        pose1="localization/comparison/gnss_heading",
        pose1_config=components(5),
    )
    nodes = [
        Node(
            package="robot_localization",
            executable="ekf_node",
            name=name,
            parameters=[settings],
            remappings=[("odometry/filtered", output)],
        )
        for name, settings, output in [
            ("comparison_local_ekf", local, "localization/comparison/odometry"),
            ("comparison_global_ekf", global_filter, "localization/comparison/pose"),
        ]
    ]
    nodes.append(
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="comparison_lifecycle_manager",
            parameters=[
                {
                    "autostart": True,
                    "bond_timeout": 0.0,
                    "node_names": ["comparison_local_ekf", "comparison_global_ekf"],
                }
            ],
        )
    )
    return LaunchDescription([DeclareLaunchArgument("use_sim_time", default_value="false"), *nodes])
