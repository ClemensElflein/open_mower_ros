"""Launch the Nav2 host and its lifecycle activation helper in a shared namespace."""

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


#: Ordered Nav2 lifecycle servers shared by the host and startup helper.
NAVIGATION_NODES = ('planner_server', 'controller_server', 'behavior_server', 'bt_navigator', 'docking_server')
#: Default simulator footprint as a Nav2 polygon in metres around base_link.
SIM_FOOTPRINT = '[[0.30, 0.22], [0.30, -0.22], [-0.30, -0.22], [-0.30, 0.22]]'


def start_navigation(context):
    """Configure the Nav2 host and coordinate its lifecycle with the activation helper."""
    standalone = IfCondition(LaunchConfiguration('standalone')).evaluate(context)
    autostart = LaunchConfiguration('autostart')
    autostart_enabled = IfCondition(autostart).evaluate(context)
    startup_status = None
    restart_pending = False
    # Launch drops a group action's scope before delivering process exits.
    # Capture the evaluated namespace, clock and arguments for a restarted group.
    arguments = {key: LaunchConfiguration(key).perform(context) for key in
                 ('namespace', 'autostart', 'standalone', 'bond_timeout', 'use_sim_time',
                  'cmd_vel_topic', 'odom_topic', 'footprint', 'params_file')}
    resolved_namespace = context.launch_configurations.get('ros_namespace', '/')

    def restart():
        """Rebuild the navigation group after a delay using its captured launch scope."""
        group = GroupAction(launch_configurations=arguments, actions=[
            PushRosNamespace(resolved_namespace),
            SetParameter(name='use_sim_time', value=LaunchConfiguration('use_sim_time')),
            OpaqueFunction(function=start_navigation),
        ])
        return [LogInfo(msg='Navigation host stopped unexpectedly. Restarting its lifecycle group.'),
                TimerAction(period=2.0, actions=[group])]

    def startup_exited(event, launch_context):
        """Finish a pending restart or propagate activation failure to the host or launch."""
        nonlocal startup_status
        startup_status = event.returncode
        if launch_context.is_shutdown:
            return
        if restart_pending:
            return restart()
        if event.returncode == 0:
            return
        if standalone:
            raise RuntimeError(f'Navigation startup exited with status {event.returncode}. Inspect the Nav2 logs.')
        return [EmitEvent(event=ShutdownProcess(process_matcher=matches_action(host)))]

    def host_exited(event, launch_context):
        """Handle standalone exit or coordinate a restart after an unexpected host failure."""
        nonlocal restart_pending
        if launch_context.is_shutdown:
            return
        if not standalone:
            # A signal can kill the host before startup finishes. The host can
            # also return a normal error at startup when its configuration is invalid.
            restart_pending = ((startup_status is None and event.returncode < 0) or
                               (startup_status == 0 and event.returncode != 0))
            if autostart_enabled and startup_status is None:
                # Restarting under the same ROS names requires the outstanding
                # activation helper to exit before another lifecycle request.
                return [EmitEvent(event=ShutdownProcess(process_matcher=matches_action(startup)))]
            if restart_pending:
                return restart()
            return
        if event.returncode != 0:
            raise RuntimeError(f'Navigation host exited with status {event.returncode}. Inspect the Nav2 logs.')
        return [EmitEvent(event=Shutdown(reason='Navigation host exited.'))]

    share = FindPackageShare('openmower_navigation')
    namespace = LaunchConfiguration('namespace')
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
    """Declare navigation parameters and scope the host and helper to one namespace."""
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
