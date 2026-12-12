"""Exercise synthetic ROS Joy messages through the selector and real mission guard."""

from contextlib import contextmanager
import json
from pathlib import Path
import subprocess
import time
import uuid

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
from nav_msgs.msg import Path as RecordingPath
from openmower_interfaces.msg import ActuatorCommand, HardwareStatus, LocalizationStatus, MissionState
from openmower_interfaces.srv import GetMap, MissionCommand
from openmower_teleop.node import Teleop, stamp_of
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Joy


class Wiring(Node):
    """Feed synthetic controller inputs and observe the resulting commands and map edits."""

    def __init__(self):
        """Attach a gamepad and remote inputs to the simulated mission interfaces."""
        super().__init__('gamepad_test')
        self.state = MissionState()
        self.permits = []
        self.moves = []
        self.events = []
        self.position = (1.0, 1.0)
        self.samples = []
        self.share_mission = False
        self.share_hardware = False
        self.publish_position = True
        self.test_executor = SingleThreadedExecutor()
        self.test_executor.add_node(self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(MissionState, 'mission/state', self.set_state, latched)
        self.create_subscription(MissionState, 'mission/transitions', self.events.append, 50)
        self.create_subscription(ActuatorCommand, 'hardware/command', self.permits.append, 10)
        self.create_subscription(RecordingPath, 'mission/recording_path', self.set_samples, latched)
        self.create_subscription(TwistStamped, 'teleop/selected_cmd_vel', self.moves.append, qos_profile_sensor_data)
        self.joystick = self.create_publisher(Joy, 'teleop/joy', qos_profile_sensor_data)
        self.remote = self.create_publisher(TwistStamped, 'cmd_vel_manual', qos_profile_sensor_data)
        self.other_remote = self.create_publisher(TwistStamped, 'cmd_vel_manual', qos_profile_sensor_data)
        self.hardware = self.create_publisher(HardwareStatus, 'hardware/status', qos_profile_sensor_data)
        self.selector_state = self.create_publisher(MissionState, 'gamepad_test/input_state', latched)
        self.selector_hardware = self.create_publisher(
            HardwareStatus, 'gamepad_test/input_hardware', qos_profile_sensor_data)
        self.position_status = self.create_publisher(LocalizationStatus, 'localization/status', qos_profile_sensor_data)
        self.pose = self.create_publisher(PoseWithCovarianceStamped, 'localization/pose', qos_profile_sensor_data)
        self.control = self.create_client(MissionCommand, 'mission/command')
        self.map = self.create_client(GetMap, 'map/get')
        self.create_timer(0.025, self.publish_hardware)

    def set_state(self, value):
        """Store the mission snapshot and optionally forward it to the selector."""
        self.state = value
        if self.share_mission:
            self.selector_state.publish(value)

    def set_samples(self, value):
        """Record the planar points collected during map recording."""
        self.samples = [(sample.pose.position.x, sample.pose.position.y) for sample in value.poses]

    def publish_hardware(self):
        """Publish timestamped hardware and pose inputs for the selected test state."""
        stamp = self.get_clock().now().to_msg()
        hardware = HardwareStatus(session_id='fixture', profile='v2', online=True, emergency_known=True, drive_ready=True)
        hardware.header.stamp = stamp
        self.hardware.publish(hardware)
        if self.share_hardware:
            self.selector_hardware.publish(hardware)
        if not self.publish_position:
            return
        localization = LocalizationStatus(position_valid=True, heading_valid=True, odometry_valid=True,
                                          gnss_enabled=True, position_accuracy=0.02)
        localization.header.stamp = stamp
        self.position_status.publish(localization)
        pose = PoseWithCovarianceStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = 'map'
        pose.pose.pose.position.x, pose.pose.pose.position.y = self.position
        pose.pose.pose.orientation.w = 1.0
        self.pose.publish(pose)

    def joy(self, *buttons, drive=0.0, steer=0.0, hat=0.0):
        """Send a joystick sample with explicit buttons, axes and directional pad."""
        joy = Joy(axes=[steer, drive, 0.0, 0.0, 0.0, 0.0, 0.0, hat],
                  buttons=[int(index in buttons) for index in range(11)])
        joy.header.stamp = self.get_clock().now().to_msg()
        self.joystick.publish(joy)

    def velocity(self, speed, publisher=None):
        """Publish a stamped speed from the chosen remote source."""
        twist = TwistStamped()
        twist.header.frame_id = 'base_link'
        twist.header.stamp = self.get_clock().now().to_msg()
        twist.twist.linear.x = speed
        (self.remote if publisher is None else publisher).publish(twist)

    def wait(self, predicate, name, emit=None, timeout=5.0):
        """Process callbacks and optionally refresh input until a test condition holds."""
        deadline = time.monotonic() + timeout
        next_publish = 0.0
        while not predicate() and time.monotonic() < deadline:
            if emit is not None and time.monotonic() >= next_publish:
                emit()
                next_publish = time.monotonic() + 0.035
            self.test_executor.spin_once(timeout_sec=0.01)
        assert predicate(), (name, self.state, self.permits[-1:])

    def start_recording(self):
        """Request a recording session and wait for the mission state change."""
        self.wait(lambda: self.control.service_is_ready() and 'StartRecording' in self.state.allowed_commands,
                  'recording readiness')
        # The mission only caches an available map on its next refresh.
        deadline = time.monotonic() + 5.0
        while True:
            request = MissionCommand.Request(command='StartRecording', request_id=str(uuid.uuid4()))
            response = self.control.call_async(request)
            self.wait(response.done, 'recording command')
            if response.result().accepted:
                break
            assert 'Wait for the map service' in response.result().message and time.monotonic() < deadline, response.result()
        self.wait(lambda: self.state.state == 'Recording', 'recording session')

    def map_document(self):
        """Read and decode the persisted map through its ROS service."""
        response = self.map.call_async(GetMap.Request())
        self.wait(response.done, 'map read')
        assert response.result().success
        return json.loads(response.result().map_json)

    def assert_stopped(self, emit):
        """Require consecutive disabled permits while the test input remains active."""
        # Check multiple real guard updates for transient permits while input is held.
        first = len(self.permits)
        self.wait(lambda: len(self.permits) >= first + 6, 'continued stopped permits', emit)
        assert all(not permit.enable_drive and not permit.enable_blade and
                   permit.twist.linear.x == 0.0 for permit in self.permits[first:])

    def wait_drive(self, speed, emit=None):
        """Require the requested drive speed with blade power disabled."""
        first = len(self.permits)
        self.wait(lambda: len(self.permits) > first and
                  self.permits[-1].enable_drive == (speed != 0.0) and
                  self.permits[-1].twist.linear.x == pytest.approx(speed),
                  f'guarded drive {speed}', emit)
        assert not self.permits[-1].enable_blade

    def wait_selected(self, speed, emit, samples=1):
        """Check new manual velocity samples from the selected input source."""
        start = self.get_clock().now().nanoseconds

        def observed():
            """Ignore motion messages stamped before the current selection check."""
            return [move for move in self.moves if stamp_of(move) > start]

        self.wait(lambda: sum(move.twist.linear.x == pytest.approx(speed)
                              for move in observed()) >= samples, f'selected speed {speed}', emit)
        return observed()

    def observe_joy(self, selector, emit, neutral):
        """Wait for a new joystick packet with the expected neutral state."""
        start = self.get_clock().now().nanoseconds

        def received():
            """Check the selector's observation stamp and neutral flag."""
            observation = selector.authority.inputs.get('joy')
            return observation and observation.stamp > start and observation.neutral == neutral

        self.wait(received, 'selector observed new Joy packet', emit)

    def sync_command(self, selector):
        """Wait for the selector to observe the current mission state."""
        self.wait(lambda: selector.mission and selector.mission[0].revision == self.state.revision and
                  selector.pending is None,
                  'selector observed current command revision')

    def move_pose(self, point, emit=None):
        """Change position between samples and wait for fresh localization."""
        # Require a fresh pose after moving, so a recording edge can't sample the
        # previous fixture pose before the mission receives the new one.
        self.publish_position = False
        stale = 'SampleRecording=POSITION_NOT_READY'
        self.wait(lambda: stale in self.state.command_rejections, 'previous pose expired', emit)
        self.position = point
        self.publish_position = True
        self.wait(lambda: stale not in self.state.command_rejections, 'new pose ready', emit)


@contextmanager
def running(package, executable, *arguments):
    """Keep an installed ROS executable alive for the scope of a test."""
    binary = Path(get_package_prefix(package)) / 'lib' / package / executable
    process = subprocess.Popen([str(binary), '--ros-args', *arguments])
    try:
        yield process
        assert process.poll() is None, (executable, process.returncode)
    finally:
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=4)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=2)


@pytest.fixture
def graph(tmp_path):
    """Provide an isolated map, mission and virtual controller for each test."""
    device = tmp_path / 'controller'
    device.symlink_to('/dev/null')
    rclpy.init(args=['--ros-args', *selector_args(device, 'openmower_teleop:')])
    wiring = Wiring()
    try:
        with (running('openmower_map', 'map_server', '-p', f'path:={tmp_path / "map.json"}'),
              running('openmower_mission', 'mission_node', '-p', f'checkpoint_path:={tmp_path / "checkpoint"}',
                      '-p', 'publish_yasmin_viewer:=false', '-p', 'require_nav2_lifecycle:=false',
                      '-r', 'cmd_vel_manual:=teleop/selected_cmd_vel')):
            wiring.wait(wiring.map.service_is_ready, 'map service')
            yield wiring, device
    finally:
        wiring.test_executor.shutdown()
        wiring.destroy_node()
        rclpy.try_shutdown()


def selector_args(device, scope=''):
    """Build scoped ROS parameter overrides for the test controller."""
    return ('-p', f'{scope}gamepad_profile:=xbox360', '-p', f'{scope}gamepad_device:={device}')


@contextmanager
def ready_selector(mower):
    """Attach the selector to the fixture executor and wait for readiness."""
    node = Teleop()
    mower.test_executor.add_node(node)
    try:
        # Discovery of the Joy subscription alone says nothing about whether
        # the selector has observed the current manual authority epoch.
        mower.wait(lambda: mower.joystick.get_subscription_count() > 0 and
                  node.output.get_subscription_count() >= 2 and
                  node.authority.epoch == (mower.state.session_id, 'fixture') and
                  node.control.service_is_ready(), 'selector input, output and command readiness')
        yield node
    finally:
        mower.test_executor.remove_node(node)
        node.destroy_node()


def test_deadman_rearm_and_exclusive_remote_handoff(graph):
    """Check neutral rearming and exclusive control during source changes."""
    mower, device = graph
    mower.start_recording()
    with ready_selector(mower) as node:
        held = lambda: mower.joy(0, drive=0.5)
        mower.observe_joy(node, held, neutral=False)
        mower.assert_stopped(held)
        mower.observe_joy(node, mower.joy, neutral=True)
        mower.wait_selected(0.0, lambda: mower.joy(0), samples=3)
        mower.wait_drive(0.25, held)

        def competing_remote():
            """Send remote velocity updates while the joystick requests motion."""
            mower.joy(0, drive=0.5)
            mower.velocity(0.0 if len(mower.moves) % 2 else -0.3)

        moves = mower.wait_selected(0.25, competing_remote, samples=6)
        assert all(move.twist.linear.x == 0.25 for move in moves)
        mower.wait_drive(0.0, lambda: (mower.joy(), mower.velocity(-0.3)))
        mower.assert_stopped(lambda: mower.velocity(-0.3))
        mower.wait_selected(0.0, lambda: mower.velocity(0.0), samples=3)
        mower.wait_drive(-0.3, lambda: mower.velocity(-0.3))

        def competing_publishers():
            """Exercise overlapping remote publishers during an active joystick request."""
            mower.velocity(0.0 if len(mower.moves) % 2 else 0.3, mower.other_remote)
            mower.velocity(-0.3)
            held()

        moves = mower.wait_selected(-0.3, competing_publishers, samples=6)
        assert all(move.twist.linear.x == -0.3 for move in moves)
        mower.wait_drive(0.0, held)
        mower.observe_joy(node, held, neutral=False)
        mower.assert_stopped(held)
        mower.observe_joy(node, mower.joy, neutral=True)
        mower.wait_selected(0.0, lambda: mower.joy(4), samples=3)
        mower.wait_drive(0.55, lambda: mower.joy(4, drive=0.55))

        device.unlink()
        device.symlink_to('/dev/zero')
        held = lambda: mower.joy(4, drive=0.55)
        mower.wait_drive(0.0, held)
        mower.observe_joy(node, held, neutral=False)
        mower.assert_stopped(held)
        mower.observe_joy(node, mower.joy, neutral=True)
        mower.wait_selected(0.0, lambda: mower.joy(0), samples=3)
        mower.wait_drive(0.25, lambda: mower.joy(0, drive=0.5))
    mower.wait_drive(0.0)
    with ready_selector(mower) as node:
        mower.observe_joy(node, lambda: mower.joy(0, drive=0.5), neutral=False)
        mower.assert_stopped(lambda: (mower.joy(0, drive=0.5), mower.velocity(0.4)))


def test_installed_selector_waits_for_a_fresh_epoch_and_neutral(graph):
    """Require fresh neutral input after the installed selector starts."""
    mower, device = graph
    mower.start_recording()
    with running('openmower_teleop', 'teleop_node', *selector_args(device),
                 '-r', 'mission/state:=gamepad_test/input_state', '-r', 'hardware/status:=gamepad_test/input_hardware'):
        mower.wait(lambda: mower.joystick.get_subscription_count() > 0 and
                  mower.remote.get_subscription_count() > 0 and
                  mower.selector_state.get_subscription_count() > 0 and
                  mower.selector_hardware.get_subscription_count() > 0 and
                  mower.count_publishers('teleop/selected_cmd_vel') == 1, 'installed selector discovery')

        def held():
            """Keep both input sources active across selector startup."""
            mower.joy(0, drive=0.5)
            mower.velocity(0.4)

        mower.assert_stopped(held)
        mower.share_mission = True
        start = mower.get_clock().now().nanoseconds
        mower.wait(lambda: stamp_of(mower.state) > start, 'relayed mission state', held)
        mower.assert_stopped(held)
        assert not mower.moves

        mower.share_hardware = True
        # A zero from a different DDS publisher proves an enabled epoch without
        # letting the startup-held operator acquire authority.
        mower.wait_selected(0.0, lambda: (held(), mower.velocity(0.0, mower.other_remote)), samples=3)
        mower.assert_stopped(held)
        assert all(move.twist.linear.x == 0.0 for move in mower.moves)

        mower.wait_selected(0.0, lambda: mower.velocity(0.0), samples=3)
        mower.wait_drive(0.4, lambda: mower.velocity(0.4))


def test_recording_edges_collect_polygon_and_dock_over_guarded_service(graph):
    """Check that button edges record one polygon and dock through mission commands."""
    mower, _ = graph
    mower.start_recording()
    with ready_selector(mower) as node:
        dock = lambda: mower.joy(2)
        mower.observe_joy(node, dock, neutral=False)
        assert mower.state.substate == 'mow'
        assert not mower.map_document()['docking_stations']

        mower.observe_joy(node, mower.joy, neutral=True)
        mower.wait(lambda: mower.state.substate == 'dock' and mower.samples == [(1.0, 1.0)],
                   'first dock edge sampled the approach', dock)
        # Repeated input from a held button must leave the approach unsaved.
        mower.move_pose((1.6, 1.0), dock)
        mower.observe_joy(node, dock, neutral=True)
        assert mower.samples == [(1.0, 1.0)]
        assert not mower.map_document()['docking_stations']

        mower.sync_command(node)
        mower.observe_joy(node, mower.joy, neutral=True)
        mower.wait(lambda: mower.state.reason_code == 'DOCK_RECORDING_SAVED',
                   'map commit after two dock edges', dock)
        assert mower.state.state == 'Recording'
        station, = mower.map_document()['docking_stations']
        assert station['approach_position'] == {'x': 1.0, 'y': 1.0}
        assert station['position'] == {'x': 1.6, 'y': 1.0}

        mower.move_pose((3.0, 3.0))
        mower.sync_command(node)
        mower.observe_joy(node, mower.joy, neutral=True)
        mower.wait(lambda: mower.state.reason_code == 'RECORDING_COLLECTION_STARTED',
                   'collection started', lambda: mower.joy(1))
        points = [(3.0, 3.0), (5.0, 3.0), (5.0, 5.0), (3.0, 5.0)]
        for index, point in enumerate(points, start=1):
            mower.position = point
            mower.wait(lambda: mower.samples == points[:index], f'collected polygon sample {index}', mower.joy)
        mower.wait(lambda: any(event.reason_code == 'RECORDING_COLLECTION_STARTED' for event in mower.events),
                   'start collection event')
        assert sum(event.reason_code == 'RECORDING_COLLECTION_STARTED' for event in mower.events) == 1

        mower.sync_command(node)
        mower.observe_joy(node, mower.joy, neutral=True)
        mower.wait(lambda: mower.state.reason_code == 'RECORDING_COLLECTION_STOPPED',
                   'collection stopped', lambda: mower.joy(1))
        mower.sync_command(node)
        mower.observe_joy(node, mower.joy, neutral=True)
        mower.wait(lambda: mower.state.reason_code == 'RECORDING_SAVED',
                   'navigation area saved', lambda: mower.joy(3, hat=1.0))
        area, = mower.map_document()['areas']
        assert area['properties']['type'] == 'nav'
        assert [(point['x'], point['y']) for point in area['outline']] == points
