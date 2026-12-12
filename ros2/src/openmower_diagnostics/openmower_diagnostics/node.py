"""ROS observations projected to local operator diagnostics."""

import math
from pathlib import Path
import signal
import time

from diagnostic_updater import Updater
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
from openmower_interfaces.msg import HardwareStatus, LocalizationStatus, MissionState
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String, UInt8MultiArray

from .catalog import FAULTS
from .health import NTRIP_CODES, assess, navigation_observation, safe_code
from .local import atomic_write, json_bytes, parse_json
from .low import LowCapture, LowOutbox
from .privacy import Privacy
from .run import COLLECTION_ERRORS, RunCapture
from .sender import Outbox


class Diagnostics(Node):
    """Publish operator readiness and manage optional capture under current consent."""

    def __init__(self):
        """Subscribe to local status sources and schedule checks on a steady clock."""
        super().__init__('openmower_diagnostics')
        config_path = self.declare_parameter('config_path', 'mower_params.yaml').value
        self.data = Path(self.declare_parameter('data_dir', '.').value)
        map_path = self.declare_parameter('map_path', '').value or self.data / 'map.json'
        self.ntrip_enabled = self.declare_parameter('ntrip_enabled', False).value
        self.privacy = Privacy(config_path, self.data, map_path)
        self.status = None
        self.observations = {}
        self.epoch = None
        self.low_epoch = None
        self.low_capture = None
        self.low_outbox = None
        self.capture = None
        self.outbox = None
        self.full_subscribers = []
        self.last_motion = None
        self.last_rtcm = None
        self.last_ntrip = ''
        self.local_error = False
        self.unknown_codes = {}
        self.storage_error = False
        self.latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(HardwareStatus, 'hardware/status', self.hardware, self.latched)
        self.create_subscription(LocalizationStatus, 'localization/status', self.localization, 5)
        self.create_subscription(MissionState, 'mission/state', self.mission, self.latched)
        self.create_subscription(String, 'gateway/status', self.gateway, self.latched)
        if self.ntrip_enabled:
            self.create_subscription(String, 'ntrip/status', self.ntrip, self.latched)
            self.create_subscription(UInt8MultiArray, 'hardware/rtcm', self.rtcm, 8)
        self.publisher = self.create_publisher(String, 'diagnostics/operator', self.latched)
        self.updater = Updater(self)
        self.updater.setHardwareID('OpenMower')
        self.updater.add('Operator readiness', self.diagnostic)
        self.create_timer(1, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def observe(self, source, message, fields):
        """Copy selected message fields into a source snapshot with wall-clock receipt time."""
        self.observations[source] = {**{field: getattr(message, field) for field in fields}, 'at': time.time()}
        return self.observations[source]

    def log_code(self, source, value):
        """Normalize status codes and warn locally when an unknown value changes."""
        code = safe_code(value)
        if code == 'COMPONENT_ERROR' and value != self.unknown_codes.get(source):
            self.unknown_codes[source] = value
            self.get_logger().warning(f'{source}: COMPONENT_ERROR from local status code {value[:128]!r}')
        return code

    def hardware(self, message):
        """Update hardware readiness and pass measured blade motion to active FULL capture."""
        value = self.observe('hardware', message, ('online', 'emergency_known', 'emergency_active', 'emergency_latched',
                                                   'drive_ready', 'blade_feedback_valid', 'dock_contact', 'charging',
                                                   'battery_low', 'motor_hot', 'rain'))
        value['code'] = self.log_code('hardware', message.fault_code)
        if self.capture:
            self.capture.blade(message.blade_feedback_valid and math.isfinite(message.blade_rpm), message.blade_rpm)

    def localization(self, message):
        """Record pose validity flags and the normalized localization fault code."""
        value = self.observe('localization', message, ('position_valid', 'heading_valid', 'odometry_valid', 'dock_pose_valid'))
        value['code'] = self.log_code('localization', message.fault_code)

    def mission(self, message):
        """Record start prerequisites and offer any completed run to the FULL outbox."""
        value = self.observe('mission', message, ('state', 'blade_off_test'))
        value.update(code=self.log_code('mission', message.reason_code), has_job=bool(message.job_id),
                     start_allowed='StartMowing' in message.allowed_commands,
                     navigation_ready=getattr(message, 'navigation_ready', None))
        if value['navigation_ready'] is False:
            value['navigation_observation'] = navigation_observation(message.detail)
        # Rejections describe all possible commands, including irrelevant
        # operations. The operator status prioritizes StartMowing.
        value['rejections'] = [item.split('=', 1)[1] for item in message.command_rejections
                               if item.startswith('StartMowing=')]
        if self.capture:
            report = self.capture.mission(message.job_id, message.state, message.blade_off_test)
            if report is not None:
                self.outbox.offer(report)

    def ntrip(self, message):
        """Track recognized stream states and clear correction freshness on interruption."""
        if message.data in NTRIP_CODES:
            self.last_ntrip = message.data
            if message.data not in {'STREAM_ACTIVE', 'STREAM_RECOVERED', 'RTCM_CRC_ERROR', 'RTCM_BUFFER_TRIMMED'}:
                self.last_rtcm = None

    def rtcm(self, message):
        """Mark the steady arrival time of each nonempty corrections packet."""
        if message.data:
            self.last_rtcm = time.monotonic()

    def gateway(self, message):
        """Retain connection flags from bounded gateway status messages."""
        try:
            candidate = parse_json(message.data) if len(message.data) < 4096 else None
            if isinstance(candidate, dict) and candidate.get('schema', candidate.get('schema_version')) == 1:
                self.observations['gateway'] = {'at': time.time(), 'local_connected': candidate.get('local_connected'),
                                                'owner_connected': candidate.get('owner_connected')}
        except (ValueError, RecursionError):
            return

    def plan(self, message):
        """Forward active plan JSON only while a FULL capture is configured."""
        if self.capture:
            self.capture.plan(message.data)

    def motion(self, message):
        """Cache finite forward speed and receipt time for trace velocity estimates."""
        if message.header.frame_id == 'base_link' and math.isfinite(message.twist.linear.x):
            self.last_motion = (message.twist.linear.x, time.monotonic())

    def pose(self, message):
        """Sample a qualified map pose with optional velocity projected from recent motion."""
        if self.capture is None or message.header.frame_id != 'map':
            return
        previous = self.observations.get('localization', {})
        if not previous.get('heading_valid') or not (previous.get('position_valid') or previous.get('odometry_valid')):
            return
        if time.time() - previous['at'] > 2:
            return
        p, q = message.pose.pose.position, message.pose.pose.orientation
        if not all(math.isfinite(value) for value in (p.x, p.y, q.x, q.y, q.z, q.w)):
            return
        if abs(math.hypot(q.x, q.y, q.z, q.w) - 1.0) > 0.01:
            return
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        velocity = None
        if self.last_motion and time.monotonic() - self.last_motion[1] < 0.5:
            speed = self.last_motion[0]
            velocity = [speed * math.cos(yaw), speed * math.sin(yaw)]
        self.capture.pose(p.x, p.y, yaw, velocity)

    def telemetry_tick(self):
        """Rebuild capture subscriptions and outboxes when their consent epochs change."""
        epoch, _ = self.privacy.grant()
        if epoch != self.epoch:
            for subscription in self.full_subscribers:
                self.destroy_subscription(subscription)
            self.full_subscribers = []
            self.capture = None
            self.last_motion = None
            if self.outbox:
                self.outbox.close()
                self.outbox = None
            self.epoch = epoch
            if epoch:
                self.capture = RunCapture(self.privacy.map)
                self.outbox = Outbox(self.privacy, epoch)
                self.full_subscribers.extend([
                    self.create_subscription(String, 'mission/active_plan', self.plan, self.latched),
                    self.create_subscription(PoseWithCovarianceStamped, 'localization/pose', self.pose, 5),
                    self.create_subscription(TwistStamped, 'hardware/twist', self.motion, qos_profile_sensor_data),
                ])
        low_epoch, profile = self.privacy.low_grant()
        if low_epoch != self.low_epoch:
            if self.low_outbox:
                self.low_outbox.close()
            self.low_outbox = None
            self.low_capture = None
            self.low_epoch = low_epoch
            if low_epoch:
                self.low_outbox = LowOutbox(self.privacy, low_epoch)
                self.low_capture = LowCapture(self.low_outbox, profile['tasks'])
        if epoch is None and low_epoch is None:
            self.privacy.reconcile()

    def tick(self):
        """Reconcile consent, assess health and publish and persist the operator snapshot."""
        try:
            self.telemetry_tick()
        except COLLECTION_ERRORS:
            if not self.local_error:
                self.get_logger().error('COMPONENT_ERROR: project telemetry local state could not be reconciled')
            self.local_error = True
        else:
            self.local_error = False
        if self.ntrip_enabled:
            self.observations['ntrip'] = {'at': time.time(), 'code': self.last_ntrip,
                                          'rtcm_recent': self.last_rtcm is not None and
                                          time.monotonic() - self.last_rtcm < 10}
        status = assess(self.privacy.config, self.data, self.privacy.map, observations=self.observations,
                        previous=self.status, ntrip_enabled=self.ntrip_enabled)
        try:
            atomic_write(self.data / 'run/diagnostics.json', json_bytes(status))
        except OSError:
            if not self.storage_error:
                self.get_logger().error('CHECKPOINT_UNAVAILABLE: local diagnostics snapshot could not be saved')
            self.storage_error = True
        else:
            self.storage_error = False
        self.status = status
        if self.low_capture:
            self.low_capture.observe(status)
        if self.capture:
            self.capture.faults(event['code'] for event in status['faults'])
        self.publisher.publish(String(data=json_bytes(status).decode()))

    def diagnostic(self, diagnostic):
        """Populate ROS diagnostic severity and guidance from the highest-priority fault."""
        if self.status is None:
            diagnostic.summary(diagnostic.STALE, 'Waiting for first operator status')
            return diagnostic
        code = self.status['first_failure']
        if code:
            entry = FAULTS[code]
            diagnostic.summary(diagnostic.ERROR if entry.severity == 'emergency' else diagnostic.WARN, entry.message)
            diagnostic.add('fault code', code)
            diagnostic.add('next check', entry.check)
            diagnostic.add('recovered when', entry.recovery)
        else:
            diagnostic.summary(diagnostic.OK, 'Current mower evidence available')
        diagnostic.add('motor stop', self.status['motor_stop'])
        return diagnostic


def main():
    """Run diagnostics and signal active telemetry workers to stop during cleanup."""
    stopping = False

    def request_stop(*_):
        """Ask the executor loop to exit without interrupting cleanup."""
        nonlocal stopping
        stopping = True

    # ROS launch can send a second signal while cleanup is already in progress.
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Diagnostics()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while not stopping and rclpy.ok():
            executor.spin_once(timeout_sec=0.1)
    finally:
        executor.shutdown()
        if node.outbox:
            node.outbox.close()
        if node.low_outbox:
            node.low_outbox.close()
        node.destroy_node()
        rclpy.try_shutdown(uninstall_handlers=False)
