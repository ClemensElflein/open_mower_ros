from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, GroupAction, LogInfo, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.events import Shutdown, matches_action
from launch.events.process import ShutdownProcess
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, PushRosNamespace, SetParameter
from launch_ros.descriptions import ParameterFile
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml


NAVIGATION_NODES = ('planner_server', 'controller_server', 'behavior_server', 'bt_navigator', 'docking_server')
SIM_FOOTPRINT = '[[0.30, 0.22], [0.30, -0.22], [-0.30, -0.22], [-0.30, 0.22]]'


def start_navigation(context):
    standalone = IfCondition(LaunchConfiguration('standalone')).evaluate(context)
    activated = False

    def startup_exited(event, launch_context):
        nonlocal activated
        activated = event.returncode == 0
        if event.returncode == 0 or launch_context.is_shutdown:
            return
        if standalone:
            raise RuntimeError(f'Navigation startup exited with status {event.returncode}. Inspect the Nav2 logs.')
        return [EmitEvent(event=ShutdownProcess(process_matcher=matches_action(host)))]

    def host_exited(event, launch_context):
        if launch_context.is_shutdown:
            return
        if not standalone:
            if activated and event.returncode != 0:
                # Restart the entire lifecycle group after a running host dies.
                # A configuration failure never enters this branch. Mission
                # retains its checkpoint and requires separate motion authority.
                return [LogInfo(msg='Navigation host stopped unexpectedly. Restarting its lifecycle group.'),
                        TimerAction(period=2.0, actions=[OpaqueFunction(function=start_navigation)])]
            return [EmitEvent(event=ShutdownProcess(process_matcher=matches_action(startup)))]
        if event.returncode != 0:
            raise RuntimeError(f'Navigation host exited with status {event.returncode}. Inspect the Nav2 logs.')
        return [EmitEvent(event=Shutdown(reason='Navigation host exited.'))]

    share = FindPackageShare('openmower_navigation')
    namespace = LaunchConfiguration('namespace')
    autostart = LaunchConfiguration('autostart')
    cmd_vel = LaunchConfiguration('cmd_vel_topic')
    parameters = ParameterFile(RewrittenYaml(
        source_file=LaunchConfiguration('params_file'), root_key=namespace, convert_types=False,
        param_rewrites={'footprint': LaunchConfiguration('footprint'),
                        'odom_topic': LaunchConfiguration('odom_topic')}), allow_substs=True)
    transit = PathJoinSubstitution([share, 'config', 'transit.xml'])
    host = Node(
        package='openmower_navigation', executable='navigation_host', output='screen', on_exit=host_exited,
        parameters=[parameters, {
            'node_names': list(NAVIGATION_NODES),
            'autostart': False,
            'bond_timeout': ParameterValue(LaunchConfiguration('bond_timeout'), value_type=float),
            'default_nav_to_pose_bt_xml': transit,
        }], remappings=[('cmd_vel', cmd_vel)])
    startup = Node(
        package='openmower_navigation', executable='activate_navigation', output='screen',
        condition=IfCondition(autostart), on_exit=startup_exited, parameters=[{
            'managed_nodes': list(NAVIGATION_NODES),
            'odom_topic': LaunchConfiguration('odom_topic'),
        }])
    return [host, startup]


def generate_launch_description():
    share = FindPackageShare('openmower_navigation')
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('standalone', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('bond_timeout', default_value='4.0'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='cmd_vel'),
        DeclareLaunchArgument('odom_topic', default_value='odom'),
        DeclareLaunchArgument('footprint', default_value=SIM_FOOTPRINT,
                              description='Polygon measured around base_link in meters'),
        DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution([share, 'config', 'nav2.yaml'])),
        GroupAction([
            PushRosNamespace(LaunchConfiguration('namespace')),
            SetParameter(name='use_sim_time', value=LaunchConfiguration('use_sim_time')),
            OpaqueFunction(function=start_navigation),
        ]),
    ])
