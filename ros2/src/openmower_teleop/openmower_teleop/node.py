"""Select physical or remote manual input before the mission actuator guard."""

import math
from pathlib import Path
import stat
import time
import uuid

import rclpy
from geometry_msgs.msg import TwistStamped
from openmower_interfaces.msg import HardwareStatus, MissionState
from openmower_interfaces.srv import MissionCommand
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Joy

from .authority import Authority
from .profiles import PROFILES


#: Seconds before an input sample is stale or a silent controller loses authority.
INPUT_TIMEOUT = 0.18
#: Maximum age in seconds of mission and hardware observations used to enable control.
STATE_TIMEOUT = 0.6
#: Keep only the newest best-effort velocity, joystick or hardware sample.
SENSOR = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
#: Receive the latest reliable mission state even when subscribing after publication.
MISSION_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
#: Mission transitions that require fresh neutral input within the same session.
REARM_REASONS = frozenset({'RECORDING_STARTED', 'DOCK_RECORDING_SAVED', 'OPERATOR_PAUSE'})


def stamp_of(message):
    """Convert a ROS header timestamp to integer nanoseconds."""
    stamp = message.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def publisher_identity(metadata):
    """Distinguish publishers by middleware and global ID, rejecting missing or zero IDs."""
    gid = metadata['publisher_gid']
    return (gid['implementation_identifier'], gid['data']) if gid and any(gid['data']) else None


def device_identity(path):
    """Identify the current joystick device instance or return None if unavailable."""
    try:
        info = path.stat()
    except OSError:
        return None
    if not stat.S_ISCHR(info.st_mode):
        return None
    return info.st_dev, info.st_ino, info.st_rdev, info.st_ctime_ns


class Teleop(Node):
    """Select manual drive and gamepad commands while the mission is recording."""

    def __init__(self):
        """Configure speed limits, input subscriptions and a steady-clock expiry timer."""
        super().__init__('openmower_teleop')
        profile = self.declare_parameter('gamepad_profile', '').value
        device = self.declare_parameter('gamepad_device', '/dev/input/js0').value
        self.max_drive = self.declare_parameter('max_drive_speed', 0.75).value
        self.max_turn = self.declare_parameter('max_turn_speed', 1.5).value
        if profile and profile not in PROFILES:
            raise ValueError(f'Unsupported gamepad profile {profile}')
        if not all(math.isfinite(value) and value > 0.0 for value in (self.max_drive, self.max_turn)):
            raise ValueError('Manual drive and turn limits must be positive')
        self.profile = PROFILES.get(profile)
        self.device_path = Path(device)
        if self.profile and (not device or not self.device_path.is_absolute()):
            raise ValueError('Physical gamepad needs an absolute Linux joystick device path')
        self.device = None
        self.mission = None
        self.hardware = None
        self.pending = None
        self.ros_time = self.get_clock().now().nanoseconds
        self.rearmed_after = self.ros_time
        self.joy_after = self.ros_time
        self.output = self.create_publisher(TwistStamped, 'teleop/selected_cmd_vel', SENSOR)
        self.authority = Authority(INPUT_TIMEOUT, self.publish, self.send_command, self.mark_released)
        self.control = self.create_client(MissionCommand, 'mission/command')
        self.create_subscription(TwistStamped, 'cmd_vel_manual', self.receive_remote, SENSOR)
        self.create_subscription(HardwareStatus, 'hardware/status', self.receive_hardware, SENSOR)
        self.create_subscription(MissionState, 'mission/state', self.receive_mission, MISSION_QOS)
        if self.profile is not None:
            self.create_subscription(Joy, 'teleop/joy', self.receive_joy, SENSOR)
        self.timer_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.02, self.refresh, clock=self.timer_clock)

    def mark_released(self):
        """Mark the ROS timestamp that subsequent arming samples must exceed."""
        self.rearmed_after = self.ros_time

    def refresh(self):
        """Recheck sessions and device identity, expire pending work and return steady time."""
        now = time.monotonic()
        current_stamp = self.get_clock().now().nanoseconds
        if current_stamp < self.ros_time:
            self.mission = self.hardware = None
            self.joy_after = current_stamp
            self.authority.enable(None)
        self.ros_time = current_stamp
        if self.profile is not None:
            identity = device_identity(self.device_path)
            if self.device != identity:
                self.authority.lose_input('joy')
                self.device = identity
                self.joy_after = self.ros_time
        mission = self.observed(self.mission, now)
        hw = self.observed(self.hardware, now)
        if (mission is not None and mission.state == 'Recording' and hw is not None and
                hw.online and hw.drive_ready and hw.emergency_known and not hw.emergency_active and
                not hw.emergency_latched and mission.session_id and hw.session_id):
            epoch = (mission.session_id, hw.session_id)
        else:
            epoch = None
        self.authority.enable(epoch)
        self.authority.tick(now)
        if self.pending is not None and now >= self.pending[1]:
            future, _ = self.pending
            self.pending = None
            self.control.remove_pending_request(future)
        return now

    def fresh(self, stamp, timeout):
        """Check a ROS timestamp against a timeout in seconds with 30 ms of clock skew."""
        return stamp > 0 and -0.03 <= (self.ros_time - stamp) / 1e9 <= timeout

    def observed(self, previous, now):
        """Return a state sample only while both source and receipt times remain fresh."""
        if previous is None:
            return None
        message, received = previous
        if now - received <= STATE_TIMEOUT and self.fresh(stamp_of(message), STATE_TIMEOUT):
            return message
        return None

    def remember(self, previous, message):
        """Retain the latest fresh state per session with its monotonic arrival time."""
        now = self.refresh()
        old = self.observed(previous, now)
        if old is not None and message.session_id == old.session_id and stamp_of(message) <= stamp_of(old):
            return previous
        if not self.fresh(stamp_of(message), STATE_TIMEOUT):
            return previous
        return message, now

    def receive_mission(self, message):
        """Apply mission updates and require neutral input after rearming transitions."""
        before = self.mission
        self.mission = self.remember(before, message)
        if (self.mission is not before and before is not None and message.revision != before[0].revision and
                message.reason_code in REARM_REASONS):
            self.authority.release()
        self.refresh()

    def receive_hardware(self, message):
        """Reevaluate manual authority when hardware readiness or session state changes."""
        self.hardware = self.remember(self.hardware, message)
        self.refresh()

    def receive_remote(self, message, metadata):
        """Admit fresh planar commands within speed limits or revoke the offending input."""
        now = self.refresh()
        identity = publisher_identity(metadata)
        if identity is None:
            return
        stamp = stamp_of(message)
        twist = message.twist
        if (message.header.frame_id not in ('base_link', '') or
                any(value != 0.0 for value in (twist.linear.y, twist.linear.z, twist.angular.x, twist.angular.y)) or
                not math.isfinite(twist.linear.x) or abs(twist.linear.x) > self.max_drive or
                not math.isfinite(twist.angular.z) or abs(twist.angular.z) > self.max_turn or
                not self.fresh(stamp, INPUT_TIMEOUT)):
            self.authority.lose_input('remote', identity)
        elif stamp > self.rearmed_after:
            self.authority.remote(identity, stamp, now, twist.linear.x, twist.angular.z)

    def receive_joy(self, message, metadata):
        """Decode fresh joystick input tied to both a physical device and a publisher."""
        now = self.refresh()
        publisher = publisher_identity(metadata)
        if self.device is None or publisher is None:
            return
        identity = (self.device, publisher)
        old = self.authority.inputs.get('joy')
        if old is not None and old.identity != identity:
            self.authority.lose_input('joy')
        stamp = stamp_of(message)
        if stamp <= max(self.rearmed_after, self.joy_after):
            return
        if not self.fresh(stamp, INPUT_TIMEOUT):
            self.authority.lose_input('joy', identity)
            return
        try:
            packet = self.profile.decode(message.axes, message.buttons)
        except ValueError:
            self.authority.lose_input('joy', identity)
            return
        self.authority.joy(identity, stamp, now, packet, self.publish_gamepad)

    def publish_gamepad(self, linear, angular):
        """Scale both velocities together to respect limits while preserving curvature."""
        ratio = max(1.0, abs(linear) / self.max_drive, abs(angular) / self.max_turn)
        self.publish(linear / ratio, angular / ratio)

    def publish(self, linear, angular):
        """Send forward speed in m/s and yaw rate in rad/s in the base_link frame."""
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'base_link'
        message.twist.linear.x = linear
        message.twist.angular.z = angular
        self.output.publish(message)

    def send_command(self, command, argument):
        """Submit one allowed gamepad command against the observed mission revision."""
        mission = self.observed(self.mission, time.monotonic())
        if (mission is None or command not in mission.allowed_commands or self.pending is not None or
                not self.control.service_is_ready()):
            return
        request = MissionCommand.Request(command=command, argument=argument, request_id=f'gamepad:{uuid.uuid4()}',
                                         check_revision=True, expected_revision=mission.revision)
        future = self.control.call_async(request)
        self.pending = future, time.monotonic() + 1.0

        def completed(result):
            """Clear the matching request and log any mission rejection."""
            if self.pending is None or result is not self.pending[0]:
                return
            self.pending = None
            response = result.result()
            if not response.accepted:
                self.get_logger().warning(f'Gamepad {command} rejected: {response.reason_code}')

        future.add_done_callback(completed)


def main():
    """Run teleoperation and release active authority on orderly shutdown."""
    rclpy.init()
    node = Teleop()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.authority.release()
        node.destroy_node()
        rclpy.try_shutdown()
