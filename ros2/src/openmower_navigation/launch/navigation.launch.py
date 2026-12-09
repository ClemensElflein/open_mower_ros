from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, Node, PushRosNamespace, SetParameter
from launch_ros.descriptions import ComposableNode, ParameterFile
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml


NAVIGATION_NODES = (
    ('nav2_planner', 'nav2_planner::PlannerServer', 'planner_server'),
    ('nav2_controller', 'nav2_controller::ControllerServer', 'controller_server'),
    ('nav2_behaviors', 'behavior_server::BehaviorServer', 'behavior_server'),
    ('nav2_bt_navigator', 'nav2_bt_navigator::BtNavigator', 'bt_navigator'),
    ('opennav_docking', 'opennav_docking::DockingServer', 'docking_server'),
)
SIM_FOOTPRINT = '[[0.30, 0.22], [0.30, -0.22], [-0.30, -0.22], [-0.30, 0.22]]'


def generate_launch_description():
    share = FindPackageShare('openmower_navigation')
    namespace = LaunchConfiguration('namespace')
    autostart = LaunchConfiguration('autostart')
    use_sim_time = LaunchConfiguration('use_sim_time')
    cmd_vel = LaunchConfiguration('cmd_vel_topic')
    parameters = ParameterFile(RewrittenYaml(
        source_file=LaunchConfiguration('params_file'), root_key=namespace, convert_types=False,
        param_rewrites={'footprint': LaunchConfiguration('footprint'),
                        'odom_topic': LaunchConfiguration('odom_topic')}), allow_substs=True)
    transit = PathJoinSubstitution([share, 'config', 'transit.xml'])
    nodes = []
    for package, plugin, name in NAVIGATION_NODES:
        extra = [{'default_nav_to_pose_bt_xml': transit}] if name == 'bt_navigator' else []
        nodes.append(ComposableNode(package=package, plugin=plugin, name=name,
                                    parameters=[parameters, *extra], remappings=[('cmd_vel', cmd_vel)]))
    nodes.append(ComposableNode(
        package='nav2_lifecycle_manager', plugin='nav2_lifecycle_manager::LifecycleManager',
        name='lifecycle_manager_navigation', parameters=[{
            'autostart': False,
            'bond_timeout': ParameterValue(LaunchConfiguration('bond_timeout'), value_type=float),
            'node_names': [name for _, _, name in NAVIGATION_NODES],
        }]))
    actions = [
        PushRosNamespace(namespace),
        SetParameter(name='use_sim_time', value=use_sim_time),
        # The lifecycle bonds and the navigator's new BT clients share a DDS participant.
        # Isolated executors let planner and controller callbacks run while the navigator activates.
        ComposableNodeContainer(
            name='navigation_container', namespace='', package='rclcpp_components',
            executable='component_container',
            arguments=['--isolated', '--executor-type', 'single-threaded'],
            # Nav2 constructs the local/global costmap child nodes itself. They read the
            # full file from process arguments, outside their parent's component parameters.
            parameters=[parameters], composable_node_descriptions=nodes, output='screen'),
    ]
    actions.append(Node(package='openmower_navigation', executable='activate_navigation',
                        condition=IfCondition(autostart), output='screen', parameters=[{
                            'managed_nodes': [name for _, _, name in NAVIGATION_NODES],
                            'odom_topic': LaunchConfiguration('odom_topic'),
                        }]))
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('bond_timeout', default_value='4.0'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='cmd_vel'),
        DeclareLaunchArgument('odom_topic', default_value='odom'),
        DeclareLaunchArgument('footprint', default_value=SIM_FOOTPRINT,
                              description='Polygon measured around base_link in meters'),
        DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution([share, 'config', 'nav2.yaml'])),
        GroupAction(actions),
    ])
