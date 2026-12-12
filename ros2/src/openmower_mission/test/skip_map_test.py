"""A map replacement or wait for cancellation cannot erase a restored job."""

import argparse
from contextlib import contextmanager
from functools import partial
import json
import os
from pathlib import Path
import shlex
import subprocess
import tempfile
from threading import Event, Thread
import time
import uuid

from geometry_msgs.msg import PoseWithCovarianceStamped
from openmower_interfaces.action import PlanCoverage
from openmower_interfaces.msg import HardwareStatus, LocalizationStatus, MissionState
from openmower_interfaces.srv import GetMap, MissionCommand
import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.context import Context
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data


#: Rejection code for a saved job whose area cannot be verified.
UNAVAILABLE = 'JOB_AREA_UNAVAILABLE'


def map_data(*ids):
    """Serialize a fixture map with ordered mowing areas and a dock selection."""
    areas = [dict(id=identifier, properties={'type': 'mow'}, outline=[
        {'x': offset + x, 'y': y} for x, y in ((0, 0), (3, 0), (3, 3), (0, 3))])
        for offset, identifier in enumerate(ids)]
    docks = [dict(id='first', properties={'active': False}, position={'x': 0.0, 'y': 0.0}, heading=0.0),
             dict(id='second', position={'x': 3.0, 'y': 0.0}, heading=0.0)]
    return json.dumps(dict(areas=areas, docking_stations=docks, selected_dock_id=None))


def checkpoint(path, area):
    """Write a paused job and return its exact contents for comparison."""
    path.write_text(f'openmower-mission-1\n"restore" "{area}" "original" "slic3r" "1" "plan" "digest" '
                    '"segment" "sample" "" 2 7 0 0 0\n')
    return path.read_text()


class Sample(Node):
    """Control map revisions and action completion while a restored job is pending."""

    def __init__(self, domain, context):
        """Serve replaceable map data and a planner with controllable cancellation."""
        super().__init__('skip_map_fixture', context=context)
        self.domain = domain
        self.state = MissionState()
        self.map = None
        self.reads = 0
        self.goal_received = Event()
        self.cancel_received = Event()
        self.end_goal = Event()
        self.group = ReentrantCallbackGroup()
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(MissionState, 'mission/state', self.set_state, qos)
        self.service = self.create_service(GetMap, 'map/get', self.get_map)
        self.control = self.create_client(MissionCommand, 'mission/command')
        self.hardware = self.create_publisher(HardwareStatus, 'hardware/status', qos)
        self.pose = self.create_publisher(PoseWithCovarianceStamped, 'localization/pose', qos_profile_sensor_data)
        self.localization = self.create_publisher(LocalizationStatus, 'localization/status', qos_profile_sensor_data)
        self.create_timer(0.04, self.publish_hardware)
        self.provider = ActionServer(self, PlanCoverage, 'coverage/plan', self.plan,
                                     cancel_callback=self.cancel, callback_group=self.group)

    def get_map(self, _request, reply):
        """Count map reads and return the selected revision and document."""
        self.reads += 1
        current = self.map
        if current is None:
            reply.reason = 'Map service failed in the fixture.'
        else:
            reply.success = True
            reply.revision, reply.map_json = current
        return reply

    def plan(self, goal):
        """Hold the goal so the test can replace the map during cancellation."""
        self.goal_received.set()
        if self.end_goal.wait(timeout=12) and goal.is_cancel_requested:
            goal.canceled()
        else:
            goal.abort()
        return PlanCoverage.Result()

    def cancel(self, _goal):
        """Signal receipt of cancellation separately from goal completion."""
        self.cancel_received.set()
        return CancelResponse.ACCEPT

    def publish_hardware(self):
        """Keep hardware and localization ready throughout the map checks."""
        hardware = HardwareStatus(session_id='hardware', online=True, emergency_known=True, drive_ready=True, blade_power_available=True,
                                  blade_feedback_valid=True)
        pose = PoseWithCovarianceStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = 'map'
        pose.pose.pose.position.x = 2.0
        pose.pose.pose.orientation.w = 1.0
        loc = LocalizationStatus(position_accuracy=0.02, position_valid=True, heading_valid=True, odometry_valid=True, gnss_enabled=True)
        hardware.header.stamp = loc.header.stamp = pose.header.stamp
        self.hardware.publish(hardware)
        self.pose.publish(pose)
        self.localization.publish(loc)

    def set_state(self, value):
        """Retain the last mission state received on this domain."""
        self.state = value

    def wait(self, predicate, name, timeout=6):
        """Spin until the check succeeds or report the last mission state."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            time.sleep(0.015)
        raise AssertionError(f'No {name}. Current state {self.state}')

    def send(self, command):
        """Submit a command and wait for the mission's decision."""
        request = MissionCommand.Request(command=command, request_id=str(uuid.uuid4()))
        reply = self.control.call_async(request)
        self.wait(reply.done, command)
        return reply.result()

    @contextmanager
    def mission(self, executable, data):
        """Start a fresh mission and wait for its initial map read."""
        self.state = MissionState()
        current_reads = self.reads
        with subprocess.Popen([executable, '--ros-args', '-p', f'checkpoint_path:={data}',
                               '-p', 'publish_yasmin_viewer:=false', '-p', 'require_nav2_lifecycle:=false',
                               '-p', 'enable_mower:=true'],
                              env={**os.environ, 'ROS_DOMAIN_ID': str(self.domain)}) as process:
            try:
                self.wait(lambda: self.control.service_is_ready() and self.state.state == 'Paused' and
                          self.reads > current_reads, 'restored job and map query')
                yield
                assert process.poll() is None
            finally:
                if process.poll() is None:
                    process.terminate()
                    process.wait(timeout=5)


def unrecognized_map(fixture, executable, directory, tag, response):
    """Keep the restored checkpoint intact when the map cannot identify its area."""
    fixture.map = response
    path = directory / tag
    original = checkpoint(path, 'west')
    with fixture.mission(executable, path):
        decision = fixture.send('SkipArea')
        assert not decision.accepted and decision.reason_code == UNAVAILABLE, decision
        assert path.read_text() == original

def stale_map(fixture, executable, directory):
    """Reject a skip when the saved job no longer matches the map."""
    fixture.map = ('original', map_data('west', 'east'))
    path = directory / 'stale'
    original = checkpoint(path, 'west')
    with fixture.mission(executable, path):
        fixture.wait(lambda: 'SkipArea' in fixture.state.allowed_commands, 'fresh map')
        fixture.destroy_service(fixture.service)
        try:
            fixture.wait(lambda: f'SkipArea={UNAVAILABLE}' in fixture.state.command_rejections,
                         'map observation expiry', timeout=8)
            decision = fixture.send('SkipArea')
            assert not decision.accepted and decision.reason_code == UNAVAILABLE, decision
            assert path.read_text() == original
        finally:
            fixture.service = fixture.create_service(GetMap, 'map/get', fixture.get_map)


def skip_after_recheck(fixture, executable, directory):
    """Confirm the map again after cancellation before changing saved progress."""
    fixture.map = ('original', map_data('west', 'east'))
    path = directory / 'during-cancel'
    checkpoint(path, 'west')
    with fixture.mission(executable, path):
        fixture.wait(lambda: 'Resume' in fixture.state.allowed_commands, 'resume readiness with implicit first dock')
        assert fixture.send('Resume').accepted
        fixture.wait(fixture.goal_received.is_set, 'owned coverage action')
        assert fixture.send('SkipArea').accepted
        fixture.wait(fixture.cancel_received.is_set, 'skip canceled the owned coverage action')
        assert fixture.state.reason_code == 'SKIP_REQUESTED' and fixture.state.confirmed_index == 7
        fixture.map = ('replacement', map_data('west', 'east'))
        fixture.end_goal.set()
        fixture.wait(lambda: fixture.state.reason_code == UNAVAILABLE, 'replacement rejected after cancellation')
        assert fixture.state.job_id == 'restore' and fixture.state.area_id == 'west'
        assert fixture.state.confirmed_index == 7
        fields = shlex.split(path.read_text().splitlines()[1])
        assert fields[:3] == ['restore', 'west', 'original'] and fields[10:12] == ['2', '7']


def known_areas(fixture, executable, directory):
    """Verify skip destinations when the restored areas are still available."""
    fixture.map = ('original', map_data('west', 'east'))
    path = directory / 'known'
    checkpoint(path, 'west')
    with fixture.mission(executable, path):
        fixture.wait(lambda: 'SkipArea' in fixture.state.allowed_commands, 'valid original map')
        assert fixture.send('SkipArea').accepted
        fixture.wait(lambda: fixture.state.reason_code == 'AREA_SKIPPED' and fixture.state.area_id == 'east',
                     'next area on the same job')
        assert fixture.state.job_id == 'restore' and fixture.state.confirmed_index == 0
        fixture.wait(lambda: 'SkipArea' in fixture.state.allowed_commands, 'last known area')
        assert fixture.send('SkipArea').accepted
        fixture.wait(lambda: fixture.state.reason_code == 'AREA_SKIPPED' and not fixture.state.job_id,
                     'explicit skip of the last known area')
        assert shlex.split(path.read_text().splitlines()[1])[:3] == ['', '', '']


@contextmanager
def isolated_sample(domain):
    """Scope the fixture and ROS context to one discovery domain."""
    context = Context()
    rclpy.init(context=context, domain_id=domain)
    fixture = Sample(domain, context)
    executor = MultiThreadedExecutor(num_threads=3, context=context)
    executor.add_node(fixture)
    worker = Thread(target=executor.spin)
    worker.start()
    try:
        yield fixture
    finally:
        fixture.end_goal.set()
        executor.shutdown()
        worker.join(timeout=3)
        fixture.destroy_node()
        rclpy.shutdown(context=context)


def main():
    """Run each map and cancellation scenario on a separate ROS domain."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mission')
    configuration = parser.parse_args()
    cases = (
        partial(unrecognized_map, tag='missing', response=None),
        partial(unrecognized_map, tag='replaced', response=('replacement', map_data('west', 'east'))),
        partial(unrecognized_map, tag='absent-area', response=('original', map_data('east'))),
        stale_map, skip_after_recheck, known_areas,
    )
    # Each case launches a new mission with separate DDS discovery. A rapidly
    # relaunched participant can take longer than the mission's startup interlock
    # to match the long-lived hardware fixture in a reused domain.
    with tempfile.TemporaryDirectory() as directory:
        for domain, scenario in enumerate(cases, start=174):
            with isolated_sample(domain) as fixture:
                scenario(fixture, configuration.mission, Path(directory))


if __name__ == '__main__':
    main()
