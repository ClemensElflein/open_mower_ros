#!/usr/bin/env python3
"""Exercise Nav2 shutdown and mower startup isolation with real launch exit events."""

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav_msgs.msg import OccupancyGrid
from openmower_interfaces.srv import GetMap, MissionCommand
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from std_srvs.srv import Trigger
import yaml


CASES = ('frozen-clock', 'manual-frozen-clock', 'invalid-planner')
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def generate_launch_description():
    """Wrap production bringup and record child statuses independently of its logs."""
    def launch_case(context):
        case = LaunchConfiguration('case').perform(context)
        work = Path(LaunchConfiguration('artifacts').perform(context))
        if case == 'invalid-planner':
            package, filename = 'openmower_bringup', 'mower.launch.py'
            args = {'config': str(work / 'mower.yaml'), 'data_dir': str(work / 'data'), 'start_sim_broker': 'true'}
        else:
            package, filename = 'openmower_navigation', 'navigation.launch.py'
            args = {'use_sim_time': 'true', 'autostart': str(case == 'frozen-clock').lower()}

        def record_exit(event, _context):
            with (work / 'process-exits.jsonl').open('a') as records:
                name = event.process_name.rsplit('-', 1)[0]
                records.write(json.dumps({'name': name, 'code': event.returncode}) + '\n')

        launch_file = Path(get_package_share_directory(package)) / 'launch' / filename
        return [
            RegisterEventHandler(OnProcessExit(on_exit=record_exit)),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(str(launch_file)), launch_arguments=args.items()),
        ]

    return LaunchDescription([
        DeclareLaunchArgument('case', choices=list(CASES)),
        DeclareLaunchArgument('artifacts'),
        OpaqueFunction(function=launch_case),
    ])


def launch_command(case, work):
    return ['ros2', 'launch', str(Path(__file__).resolve()), f'case:={case}', f'artifacts:={work}']


def exit_codes(work):
    path = work / 'process-exits.jsonl'
    if not path.exists():
        return {}
    codes = {}
    for line in path.read_text().splitlines(keepends=True):
        if line.endswith('\n'):
            entry = json.loads(line)
            codes[entry['name']] = entry['code']
    return codes


def frozen_clock(case, work):
    from smoke_navigation import Plant

    plant = Plant()
    occupancy = plant.create_publisher(OccupancyGrid, 'map', LATCHED)
    grid = OccupancyGrid()
    grid.header.frame_id = 'map'
    grid.info.width = grid.info.height = 140
    grid.info.resolution = 0.05
    grid.info.origin.orientation.w = 1.0
    grid.data = [0] * (grid.info.width * grid.info.height)
    occupancy.publish(grid)
    clock = plant.create_publisher(Clock, '/clock', 10)
    ticks = plant.create_timer(0.02, lambda: clock.publish(Clock(clock=plant.get_clock().now().to_msg())))
    with (work / 'navigation.log').open('wb') as log:
        proc = subprocess.Popen(launch_command(case, work), stdout=log, stderr=subprocess.STDOUT,
                                start_new_session=True)
    try:
        manager = 'lifecycle_manager_navigation/is_active'
        if case == 'manual-frozen-clock':
            for transition in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
                request = ChangeState.Request(transition=Transition(id=transition))
                assert plant.call(ChangeState, 'planner_server/change_state', request).success
            assert plant.call(GetState, 'planner_server/get_state', GetState.Request()).current_state.id == (
                State.PRIMARY_STATE_ACTIVE
            )
            assert not plant.call(Trigger, manager, Trigger.Request()).success
        else:
            deadline = time.monotonic() + 15
            while not plant.call(Trigger, manager, Trigger.Request()).success:
                if time.monotonic() >= deadline:
                    raise TimeoutError('Lifecycle manager did not report active Nav2 nodes')

        costmaps = ['global_costmap']
        if case == 'frozen-clock':
            costmaps.append('local_costmap')
        for name in costmaps:
            params = plant.call(GetParameters, f'{name}/{name}/get_parameters',
                                GetParameters.Request(names=['use_sim_time']))
            assert params.values[0].bool_value, f'{name} did not use the simulation clock'
        plant.destroy_timer(ticks)
        plant.destroy_publisher(clock)
        # Allow one full global costmap period with no new simulation time before interrupting the launch.
        deadline = time.monotonic() + 0.3
        while time.monotonic() < deadline:
            rclpy.spin_once(plant, timeout_sec=0.02)
        assert proc.poll() is None, exit_codes(work)
        proc.send_signal(signal.SIGINT)
        assert proc.wait(timeout=4.5) == 0, exit_codes(work)
        assert exit_codes(work).get('navigation_host') == 0, exit_codes(work)
        print(f'{case}: Nav2 host and launch exited cleanly with /clock stopped', flush=True)
    finally:
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait(timeout=3)
        plant.destroy_node()


def invalid_planner(case, work):
    from mission_roundtrip import Scenario, prepare

    scenario = Scenario(work, 'v2', '', 'fast')
    source, _, _ = prepare(work, 'v2', 'fast')
    stock = Path(get_package_share_directory('openmower_navigation')) / 'config' / 'nav2.yaml'
    nav = yaml.safe_load(stock.read_text())
    nav['planner_server']['ros__parameters']['GridBased']['plugin'] = 'mower_test::InvalidPlanner'
    override = work / 'nav2.yaml'
    override.write_text(yaml.safe_dump(nav))
    config = yaml.safe_load(source.read_text())
    config['nodes']['navigation'] = {'params_file': str(override)}
    source.write_text(yaml.safe_dump(config))
    diagnostics = []
    scenario.node.create_subscription(String, 'diagnostics/operator', diagnostics.append, LATCHED)
    try:
        scenario.launch('mower', launch_command(case, work))
        scenario.wait(lambda: exit_codes(work).get('activate_navigation') == 1
                      and exit_codes(work).get('navigation_host') == 0, 'isolated Nav2 exit', 25)
        scenario.wait(lambda: scenario.hardware and scenario.hardware.online and scenario.state
                      and diagnostics and scenario.broker_connected, 'live mower services after Nav2 exit')
        if scenario.state.state == 'Emergency':
            scenario.send('AcknowledgeEmergency', 'planner-failure-ack')
        scenario.wait(lambda: 'StartMowing=NAVIGATION_NOT_READY' in scenario.state.command_rejections,
                      'mower inhibited by its navigation guard')
        map_client = scenario.node.create_client(GetMap, 'map/get')
        scenario.wait(map_client.service_is_ready, 'live map service')
        stored_map = map_client.call_async(GetMap.Request())
        scenario.wait(stored_map.done, 'map reply')
        assert stored_map.result().success
        start = scenario.command.call_async(MissionCommand.Request(command='StartMowing', request_id='failed-nav-start'))
        scenario.wait(start.done, 'guarded start reply')
        reply = start.result()
        assert not reply.accepted and reply.reason_code == 'NAVIGATION_NOT_READY', reply
        count, stamp = len(diagnostics), scenario.hardware.header.stamp
        scenario.wait(lambda: len(diagnostics) > count and scenario.hardware.header.stamp != stamp
                      and scenario.actuators_stopped(), 'fresh diagnostics, hardware and stopped actuators')
        assert scenario.motion_permits == 0
        print('Invalid planner: mower, diagnostics, map and communications stayed live with zero motion permits',
              flush=True)
    finally:
        for child in reversed(scenario.children.copy()):
            scenario.stop(child)
        scenario.node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('case', choices=CASES)
    parser.add_argument('--artifacts', type=Path, required=True)
    args = parser.parse_args()
    args.artifacts.mkdir(parents=True, exist_ok=True)
    work = Path(tempfile.mkdtemp(prefix=f'{args.case}-', dir=args.artifacts.resolve()))
    print(f'Navigation regression artifacts in {work}', flush=True)
    rclpy.init()
    try:
        scenario = invalid_planner if args.case == 'invalid-planner' else frozen_clock
        scenario(args.case, work)
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
