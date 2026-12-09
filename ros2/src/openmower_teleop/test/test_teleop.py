"""Exercise synthetic ROS Joy messages through the selector and real mission guard."""

from contextlib import contextmanager
import json
from pathlib import Path
import subprocess
import time
import uuid

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
from openmower_interfaces.msg import ActuatorCommand, HardwareStatus, LocalizationStatus, MissionState
from openmower_interfaces.srv import GetMap, MissionCommand
import pytest
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Joy


class Wiring(Node):
    def __init__(self):
        super().__init__('gamepad_test')
        self.state = MissionState()
        self.drive = ActuatorCommand()
        self.moves = []
        self.events = []
        self.position = (1.0, 1.0)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(MissionState, 'mission/state', self.set_state, latched)
        self.create_subscription(MissionState, 'mission/transitions', self.events.append, 50)
        self.create_subscription(ActuatorCommand, 'hardware/command', self.set_drive, 10)
        self.create_subscription(TwistStamped, 'teleop/selected_cmd_vel', self.moves.append, qos_profile_sensor_data)
        self.joystick = self.create_publisher(Joy, 'teleop/joy', qos_profile_sensor_data)
        self.remote = self.create_publisher(TwistStamped, 'cmd_vel_manual', qos_profile_sensor_data)
        self.other_remote = self.create_publisher(TwistStamped, 'cmd_vel_manual', qos_profile_sensor_data)
        self.hardware = self.create_publisher(HardwareStatus, 'hardware/status', qos_profile_sensor_data)
        self.position_status = self.create_publisher(LocalizationStatus, 'localization/status', qos_profile_sensor_data)
        self.pose = self.create_publisher(PoseWithCovarianceStamped, 'localization/pose', qos_profile_sensor_data)
        self.control = self.create_client(MissionCommand, 'mission/command')
        self.map = self.create_client(GetMap, 'map/get')
        self.create_timer(0.025, self.publish_hardware)

    def set_state(self, value):
        self.state = value

    def set_drive(self, value):
        self.drive = value

    def publish_hardware(self):
        stamp = self.get_clock().now().to_msg()
        hardware = HardwareStatus(session_id='fixture', profile='v2', online=True, emergency_known=True, drive_ready=True)
        hardware.header.stamp = stamp
        self.hardware.publish(hardware)
        localization = LocalizationStatus(position_valid=True, heading_valid=True, odometry_valid=True, gnss_enabled=True)
        localization.header.stamp = stamp
        self.position_status.publish(localization)
        pose = PoseWithCovarianceStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = 'map'
        pose.pose.pose.position.x, pose.pose.pose.position.y = self.position
        pose.pose.pose.orientation.w = 1.0
        self.pose.publish(pose)

    def joy(self, *buttons, drive=0.0, steer=0.0, hat=0.0):
        joy = Joy(axes=[steer, drive, 0.0, 0.0, 0.0, 0.0, 0.0, hat],
                  buttons=[int(index in buttons) for index in range(11)])
        joy.header.stamp = self.get_clock().now().to_msg()
        self.joystick.publish(joy)

    def velocity(self, speed, publisher=None):
        twist = TwistStamped()
        twist.header.frame_id = 'base_link'
        twist.header.stamp = self.get_clock().now().to_msg()
        twist.twist.linear.x = speed
        (self.remote if publisher is None else publisher).publish(twist)

    def run(self, seconds, emit=lambda: None):
        until = time.monotonic() + seconds
        next_publish = 0.0
        while time.monotonic() < until:
            if time.monotonic() >= next_publish:
                emit()
                next_publish = time.monotonic() + 0.035
            rclpy.spin_once(self, timeout_sec=0.01)

    def wait(self, predicate, name, timeout=5.0):
        deadline = time.monotonic() + timeout
        while not predicate() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.025)
        assert predicate(), (name, self.state, self.drive)

    def start_recording(self):
        self.wait(lambda: self.control.service_is_ready() and 'StartRecording' in self.state.allowed_commands,
                  'recording readiness')
        deadline = time.monotonic() + 5.0
        while True:
            request = MissionCommand.Request(command='StartRecording', request_id=str(uuid.uuid4()))
            response = self.control.call_async(request)
            self.wait(response.done, 'recording command')
            if response.result().accepted:
                break
            assert 'Wait for the map service' in response.result().message and time.monotonic() < deadline, response.result()
            self.run(0.1)
        self.wait(lambda: self.state.state == 'Recording', 'recording session')

    def map_document(self):
        response = self.map.call_async(GetMap.Request())
        self.wait(response.done, 'map read')
        assert response.result().success
        return json.loads(response.result().map_json)

    def driver(self, expected):
        assert self.drive.enable_drive == (expected != 0.0)
        assert self.drive.twist.linear.x == pytest.approx(expected)
        assert not self.drive.enable_blade


@contextmanager
def running(package, executable, *arguments):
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
    rclpy.init()
    wiring = Wiring()
    device = tmp_path / 'controller'
    device.symlink_to('/dev/null')
    try:
        with (running('openmower_map', 'map_server', '-p', f'path:={tmp_path / "map.json"}'),
              running('openmower_mission', 'mission_node', '-p', f'checkpoint_path:={tmp_path / "checkpoint"}',
                      '-p', 'publish_yasmin_viewer:=false', '-p', 'require_nav2_lifecycle:=false',
                      '-r', 'cmd_vel_manual:=teleop/selected_cmd_vel')):
            wiring.wait(wiring.map.service_is_ready, 'map service')
            yield wiring, device
    finally:
        wiring.destroy_node()
        rclpy.try_shutdown()


def selector(device):
    return running('openmower_teleop', 'teleop_node', '-p', 'gamepad_profile:=xbox360',
                   '-p', f'gamepad_device:={device}', '-p', 'max_drive_speed:=0.75', '-p', 'max_turn_speed:=1.5')


def test_deadman_rearm_and_exclusive_remote_handoff(graph):
    mower, device = graph
    mower.start_recording()
    with selector(device):
        mower.wait(lambda: mower.joystick.get_subscription_count() > 0, 'physical input discovery')
        mower.run(0.25, lambda: mower.joy(0, drive=0.5))
        mower.driver(0.0)
        mower.run(0.1, mower.joy)
        mower.run(0.1, lambda: mower.joy(0))
        mower.run(0.2, lambda: mower.joy(0, drive=0.5))
        mower.driver(0.25)
        count = len(mower.moves)

        def competing_remote():
            mower.joy(0, drive=0.5)
            mower.velocity(0.0)
            mower.velocity(-0.3)

        mower.run(0.2, competing_remote)
        assert all(message.twist.linear.x == 0.25 for message in mower.moves[count:])
        mower.run(0.2, lambda: (mower.joy(), mower.velocity(-0.3)))
        mower.driver(0.0)
        mower.run(0.1, lambda: mower.velocity(0.0))
        mower.run(0.2, lambda: mower.velocity(-0.3))
        mower.driver(-0.3)

        def competing_publishers():
            mower.velocity(0.0, mower.other_remote)
            mower.velocity(0.3, mower.other_remote)
            mower.velocity(-0.3)
            mower.joy(0, drive=0.5)

        mower.run(0.2, competing_publishers)
        mower.driver(-0.3)
        mower.run(0.35, lambda: mower.joy(0, drive=0.5))
        mower.driver(0.0)
        mower.run(0.1, mower.joy)
        mower.run(0.1, lambda: mower.joy(4))
        mower.run(0.2, lambda: mower.joy(4, drive=0.55))
        mower.driver(0.55)
        device.unlink()
        device.symlink_to('/dev/zero')
        mower.run(0.25, lambda: mower.joy(4, drive=0.55))
        mower.driver(0.0)
        mower.run(0.1, mower.joy)
        mower.run(0.1, lambda: mower.joy(0))
        mower.run(0.2, lambda: mower.joy(0, drive=0.5))
        mower.driver(0.25)
    mower.run(0.35)
    mower.driver(0.0)
    with selector(device):
        mower.wait(lambda: mower.joystick.get_subscription_count() > 0, 'restarted physical input subscriber')
        mower.run(0.3, lambda: (mower.joy(0, drive=0.5), mower.velocity(0.4)))
        mower.driver(0.0)


def test_recording_edges_collect_polygon_and_dock_over_guarded_service(graph):
    mower, device = graph
    mower.start_recording()
    with selector(device):
        mower.wait(lambda: mower.joystick.get_subscription_count() > 0, 'physical input discovery')
        mower.run(0.2, lambda: mower.joy(2))
        assert mower.state.substate == 'mow'
        mower.run(0.15, mower.joy)
        mower.run(0.25, lambda: mower.joy(2))
        assert mower.state.substate == 'dock'
        assert not mower.map_document()['docking_stations']
        mower.position = (1.6, 1.0)
        mower.run(0.15, mower.joy)
        mower.run(0.2, lambda: mower.joy(2))
        mower.wait(lambda: mower.state.reason_code == 'DOCK_RECORDING_SAVED', 'map commit after two dock edges')
        assert mower.state.state == 'Recording'
        assert mower.map_document()['docking_stations'][0]['approach_position'] == {'x': 1.0, 'y': 1.0}
        mower.position = (3.0, 3.0)
        mower.run(0.15, mower.joy)
        mower.run(0.25, lambda: mower.joy(1))
        assert sum(event.reason_code == 'RECORDING_COLLECTION_STARTED' for event in mower.events) == 1
        for point in [(5.0, 3.0), (5.0, 5.0), (3.0, 5.0)]:
            mower.position = point
            mower.run(0.12, mower.joy)
        mower.run(0.2, lambda: mower.joy(1))
        assert mower.state.reason_code == 'RECORDING_COLLECTION_STOPPED'
        mower.run(0.15, mower.joy)
        mower.run(0.2, lambda: mower.joy(3, hat=1.0))
        mower.wait(lambda: mower.state.reason_code == 'RECORDING_SAVED', 'navigation area saved')
        areas = mower.map_document()['areas']
        assert len(areas) == 1 and areas[0]['properties']['type'] == 'nav'
        assert len(areas[0]['outline']) >= 4
