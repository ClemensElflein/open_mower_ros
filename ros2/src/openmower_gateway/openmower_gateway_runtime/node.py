"""Bridge external app contracts to ROS mission, map and observation interfaces."""

import math
import os
import pathlib
import queue
import sqlite3
import time
import uuid
from collections import deque
from dataclasses import dataclass

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
from nav_msgs.msg import Path
from openmower_gateway.msg import RpcRequest, RpcResponse, SensorReading
from openmower_gateway.srv import RegisterMethods
from openmower_interfaces.msg import HardwareStatus, HardwareTelemetry, LocalizationStatus, MissionState
from openmower_interfaces.srv import GetMap, MissionCommand, SaveMap
from rcl_interfaces.msg import Log
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String

from .heatmap import Heatmaps
from .history import History
from .owner import OwnerConfig
from .owner_http import OwnerServer
from .preview import Preview
from .rpc import Rpc
from .sensors import Sensors, blade_rpm, measured_accuracy
from .settings import FIELDS
from .simulation import Simulation
from .transport import Broker
from .wire import (
    HA_ACTIONS, HA_ACTION_BY_ID, RpcError, app_state, decode, encode, ha_action_enabled, parse_teleop,
)

#: Retain the latest reliable ROS snapshot for late subscribers.
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
#: Maximum source and receipt age in seconds for gateway observations.
FRESH_SECONDS = 1.5
#: Maximum MQTT queue age in seconds for RPC and Home Assistant commands.
COMMAND_SECONDS = 1.0
#: Minimum interval in seconds between accepted moving joystick samples.
TELEOP_MIN_PERIOD = 0.04
#: Mission parameter used to normalize displayed positioning quality.
GPS_ACCURACY = 'max_position_accuracy'
#: Mission reasons that generate a human-readable docking history event.
DOCKING_REASONS = {
    'DOCK_REQUESTED': 'Return to dock requested', 'RAIN_RETURN': 'Rain detected',
    'MANUAL_MOWING_HOLD': 'Mowing held by the operator', 'CHARGE_OR_COOLING_RETURN': 'Battery low or motor hot',
}


@dataclass
class Observation:
    """Cached ROS message paired with its monotonic arrival time in seconds."""

    message: object = None
    received: float = 0.0


class Gateway(Node):
    """Bridge ROS state and commands to local and optional external MQTT clients."""

    def __init__(self):
        """Wire ROS interfaces, history and optional services before accepting broker traffic."""
        super().__init__('mqtt_gateway')
        param = lambda name, default: self.declare_parameter(name, default).value
        fallback = pathlib.Path(os.environ.get('XDG_STATE_HOME', pathlib.Path.home() / '.local/state'))
        history_path = param('history_path', str(fallback / 'openmower/gateway.sqlite3'))
        self.deadman_seconds = param('deadman_seconds', 0.25)
        if not 0.10 <= self.deadman_seconds <= 0.5:
            raise ValueError('deadman_seconds must be between 0.10 and 0.5')
        self.version = param('version', 'ros2')
        self.datum = {
            'lat': param('datum_lat', 0.0), 'long': param('datum_long', 0.0),
            'height': param('datum_height', 0.0),
        }
        if not param('datum_set', False):
            self.datum = None
        elif (not all(math.isfinite(value) for value in self.datum.values())
              or abs(self.datum['lat']) > 90 or abs(self.datum['long']) > 180):
            raise ValueError('Invalid MQTT datum')
        self.history = History(history_path)
        self.logs = deque(maxlen=500)
        self.ingress = queue.Queue(maxsize=64)
        self.mission = Observation()
        self.outing_session = ''
        self.outing_identity = None
        gps_field = FIELDS[GPS_ACCURACY]
        self.position_accuracy_limit = gps_field.validate(param('position_accuracy_limit', gps_field.default))
        self.hardware = Observation()
        self.location = Observation()
        self.pose = Observation()
        self.battery = Observation()
        self.telemetry = Observation()
        self.motion = None
        self.sim_twist = None
        self.manual_linear_limit = param('max_drive_speed', 0.75)
        self.manual_turn_limit = param('max_turn_speed', 1.5)
        if not (math.isfinite(self.manual_linear_limit) and self.manual_linear_limit > 0
                and math.isfinite(self.manual_turn_limit) and self.manual_turn_limit > 0):
            raise ValueError('Manual drive and turn limits must be positive')
        self.manual_ready_at = 0.0
        self.neutral_generation = None
        self.ha_edges = {}
        self.map_document = None
        self.map_revision = ''
        self.map_refresh = 0.0
        self.map_reading = False
        self.map_writing = False
        self.retained = {}
        self.retained_pending = set()
        self.broker_generation = {}
        self.last_state_report = 0.0
        self.last_events = {}
        self.docking_transitions = deque(maxlen=32)
        self.active_plan = None
        self.recording_overlay = []
        self.external_overlay = []
        local_owner = param('local_owner_rpc_enabled', False)
        local_user = param('mqtt_username', '')
        local_password = param('mqtt_password', '')
        local_tls = param('mqtt_tls', False)
        if local_owner and not local_user:
            self.get_logger().warning('Owner RPC requires a named account on the local broker')
            local_owner = False
        local_host = param('mqtt_host', '127.0.0.1')
        local_port = param('mqtt_port', 1883)
        self.local = Broker(local_host, local_port,
                            param('mqtt_prefix', ''), self.enqueue, local=True,
                            username=local_user, password=local_password, tls=local_tls,
                            owner_enabled=local_owner)
        self.owner = OwnerConfig(self, param('config_path', ''), param('data_dir', str(fallback / 'openmower')),
                                 param('map_path', ''))
        self.brokers = [self.local]
        owner_host = param('external_mqtt_host', '')
        owner_port = param('external_mqtt_port', 1883)
        owner_prefix = param('external_mqtt_topic_prefix', '')
        owner_user = param('external_mqtt_username', '')
        owner_password = param('external_mqtt_password', '')
        owner_tls = param('external_mqtt_tls', False)
        owner_read_only = param('external_mqtt_read_only', False)
        if param('external_mqtt_enabled', False):
            self.brokers.append(Broker(owner_host, owner_port, owner_prefix, self.enqueue,
                                       local=False, username=owner_user, password=owner_password,
                                       tls=owner_tls, read_only=owner_read_only))

        self.manual = self.create_publisher(TwistStamped, 'cmd_vel_manual', qos_profile_sensor_data)
        self.status = self.create_publisher(String, 'gateway/status', LATCHED)
        self.command_client = self.create_client(MissionCommand, 'mission/command')
        self.map_get = self.create_client(GetMap, 'map/get')
        self.map_save = self.create_client(SaveMap, 'map/save')
        self.provider_pub = self.create_publisher(RpcRequest, 'xbot/rpc/request', 20)
        self.preview = Preview(self, param('preview_provider_action', 'coverage/providers/slic3r'))
        self.heatmaps = Heatmaps(self, param('heatmap_sensor_ids', ''), LATCHED)
        self.sensors = Sensors(self, param('sensor_limits_json', '{}'))
        self.simulation = Simulation(self, LATCHED) if param('simulation_enabled', False) else None
        self.rpc = Rpc(self)
        self.create_service(RegisterMethods, 'xbot/rpc/register', self.rpc.register)
        self.create_subscription(RpcResponse, 'xbot/rpc/response', self.rpc.provider_response, 20)
        self.create_subscription(MissionState, 'mission/state', self.receive_mission, LATCHED)
        self.create_subscription(MissionState, 'mission/transitions', self.receive_transition, 128)
        self.create_subscription(HardwareStatus, 'hardware/status',
                                 lambda msg: self.observe(self.hardware, msg), qos_profile_sensor_data)
        self.create_subscription(LocalizationStatus, 'localization/status',
                                 lambda msg: self.observe(self.location, msg), qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, 'localization/pose',
                                 self.receive_pose, qos_profile_sensor_data)
        self.create_subscription(BatteryState, 'hardware/battery', self.receive_battery,
                                 qos_profile_sensor_data)
        self.create_subscription(HardwareTelemetry, 'hardware/telemetry',
                                 lambda msg: self.observe(self.telemetry, msg), LATCHED)
        self.create_subscription(SensorReading, 'sensors/readings', self.sensors.receive,
                                 qos_profile_sensor_data)
        self.create_subscription(String, 'map/json', self.map_changed, LATCHED)
        self.create_subscription(String, 'diagnostics/operator', self.receive_diagnostics, LATCHED)
        self.create_subscription(String, 'map/overlay/json', self.receive_overlay, LATCHED)
        self.create_subscription(String, 'mission/active_plan', self.receive_plan, LATCHED)
        self.create_subscription(Path, 'mission/recording_path', self.receive_recording, LATCHED)
        self.create_subscription(Log, '/rosout', self.receive_log, 50)
        self.create_timer(0.025, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

        self.publish_json('version/json', {'version': self.version}, retained=True)
        capabilities = {'rpc': 1, 'map:json': 1, 'mqtt:params': 1, 'events': 1, 'position': 1}
        if self.owner.settings:
            capabilities['settings:preview'] = 1
        self.publish('capabilities/json', encode(capabilities), retained=True, owner_only=True)
        local_capabilities = dict(capabilities)
        if self.local.owner_enabled and self.owner.privacy is not None:
            local_capabilities['rpc:local-owner'] = 1
            local_capabilities['telemetry:owner'] = 1
        self.publish('capabilities/json', encode(local_capabilities), retained=True, local_only=True)
        self.publish_parameters()
        self.event('BOOTED')
        for broker in self.brokers:
            broker.start()
        self.owner_ui = None
        ui_enabled = param('owner_ui_enabled', local_owner and self.simulation is not None)
        ui_port = param('owner_ui_port', 8765)
        if ui_enabled and local_owner:
            try:
                self.owner_ui = OwnerServer(ui_port, local_host, local_port, self.local.prefix, local_tls)
                self.get_logger().info(f'Owner view listening at {self.owner_ui.origin}')
            except OSError:
                self.get_logger().warning('Could not start the local owner view')

    def close(self):
        """Stop manual motion and release broker, owner interface and storage resources."""
        if self.context.ok():
            self.stop_motion()
        self.event('SHUTDOWN')
        for broker in self.brokers:
            broker.close()
        if self.owner_ui is not None:
            self.owner_ui.close()
        self.owner.close()
        self.history.close()

    def publish_parameters(self):
        """Publish effective settings and datum, keeping field metadata local."""
        params = {}
        if self.datum:
            params = {f'/ll/services/gps/datum_{key}': value for key, value in self.datum.items()}
        try:
            settings = self.owner.describe_settings()
        except (ValueError, OSError, RecursionError):
            settings = None
        if settings is not None:
            params.update(settings['effective_values'] or settings['values'])
        self.publish_json('params/json', params, retained=True)
        public_info = {key: value for key, value in settings.items() if key != 'revision'} if settings else None
        self.publish('params/info/json', encode(public_info) if public_info else b'',
                     retained=True, local_only=True)

    def enqueue(self, packet):
        """Transfer MQTT input to the ROS thread without blocking a broker callback."""
        try:
            self.ingress.put_nowait(packet)
        except queue.Full:
            # Command deadlines and the mission watchdog handle absent frames.
            pass

    def publish(self, topic, payload, retained=False, local_only=False, owner_only=False):
        """Route to eligible brokers and coalesce retained updates by broker and topic."""
        for broker in self.brokers:
            if (local_only and not broker.local) or (owner_only and broker.local):
                continue
            if retained:
                key = (broker, topic)
                if self.retained.get(key) == payload:
                    continue
                self.retained[key] = payload
                self.retained_pending.add(key)
            else:
                broker.publish(topic, payload)

    def publish_json(self, topic, value, retained=False):
        """Encode a JSON value for immediate or retained publication to all brokers."""
        self.publish(topic, encode(value), retained)

    @staticmethod
    def stamp_ns(msg):
        """Read a message header's ROS timestamp as integer nanoseconds."""
        stamp = msg.header.stamp
        return stamp.sec * 10**9 + stamp.nanosec

    def received_stamp(self, msg):
        """Return the current monotonic time only if the ROS timestamp is fresh."""
        now = time.monotonic()
        return now if self.is_fresh(msg, now, now) else None

    def observe(self, target, msg):
        """Replace a cached sample only with fresh data newer than any live observation."""
        received = self.received_stamp(msg)
        if received is not None and (not self.is_fresh(target.message, target.received, received)
                                     or self.stamp_ns(msg) > self.stamp_ns(target.message)):
            target.message = msg
            target.received = received

    def is_fresh(self, msg, received, now):
        """Check both monotonic receipt age and ROS source time, allowing 150 ms of skew."""
        if msg is None or now - received > FRESH_SECONDS:
            return False
        stamp = self.stamp_ns(msg)
        # A latched sample may predate gateway startup by an arbitrary amount.
        age = (self.get_clock().now().nanoseconds - stamp) / 10**9
        return stamp != 0 and -0.15 <= age <= FRESH_SECONDS

    def fresh(self, target, now):
        """Return a cached message only while its source and receipt times remain valid."""
        return target.message if self.is_fresh(target.message, target.received, now) else None

    def receive_mission(self, msg):
        """Rearm manual input on state changes and track the outing for position history."""
        prior = self.mission.message
        self.observe(self.mission, msg)
        if self.mission.message is not msg:
            return
        if (prior is None or prior.session_id != msg.session_id or prior.state != msg.state
                or self.mission.received < self.manual_ready_at):
            self.stop_motion()
            self.neutral_generation = None
            self.manual_ready_at = self.mission.received
        if prior is not None and prior.session_id != msg.session_id:
            self.ha_edges.clear()
        identity = (msg.session_id, msg.outing_job_id, msg.outing_sequence)
        if identity != self.outing_identity:
            try:
                self.outing_session = self.history.sync_outing(*identity)
                self.outing_identity = identity
            except sqlite3.Error:
                self.outing_identity = None
                self.outing_session = ''
                self.get_logger().warning('Could not persist the current outing', throttle_duration_sec=10)
        self.receive_transition(msg)

    def receive_transition(self, msg):
        """Record one docking event per fresh mission revision across both state topics."""
        reason = DOCKING_REASONS.get(msg.reason_code)
        key = (msg.session_id, msg.revision)
        now = self.received_stamp(msg)
        if reason is None or now is None or key in self.docking_transitions:
            return
        self.docking_transitions.append(key)
        hardware = self.fresh(self.hardware, now)
        if msg.reason_code == 'CHARGE_OR_COOLING_RETURN' and hardware:
            if hardware.motor_hot:
                reason = 'Mow motor over temperature'
            elif hardware.battery_low:
                reason = 'Battery low'
        attributes = self.outing_attributes(msg)
        self.event('DOCKING', reason=reason, reason_code=msg.reason_code,
                   **attributes, **self.event_coordinates(now))

    def receive_pose(self, msg):
        """Accept finite map poses with an approximately unit orientation quaternion."""
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if (msg.header.frame_id == 'map' and all(math.isfinite(value) for value in
                (p.x, p.y, q.x, q.y, q.z, q.w)) and
                0.99 <= math.hypot(q.x, q.y, q.z, q.w) <= 1.01):
            self.observe(self.pose, msg)

    def receive_battery(self, msg):
        """Cache a current battery reading for state and sensor reports."""
        self.observe(self.battery, msg)

    def receive_log(self, msg):
        """Keep a bounded local log entry for recent-log queries."""
        self.logs.append({'t': msg.stamp.sec + msg.stamp.nanosec / 10**9, 'level': msg.level,
                          'node': msg.name[:128], 'msg': msg.msg[:512]})

    def receive_diagnostics(self, msg):
        """Retain valid operator status objects on the local broker only."""
        try:
            report = decode(msg.data)
            if isinstance(report, dict):
                self.publish('diagnostics/json', encode(report), retained=True, local_only=True)
        except (ValueError, RecursionError):
            self.get_logger().warning('Invalid operator diagnostics JSON')

    def receive_overlay(self, msg):
        """Check external polygon metadata before merging it into the displayed overlay."""
        try:
            overlay = decode(msg.data)
            polygons = overlay.get('polygons') if isinstance(overlay, dict) else None
            if not isinstance(polygons, list) or not all(
                isinstance(row, dict) and isinstance(row.get('is_closed'), (bool, int)) for row in polygons
            ):
                raise ValueError('Expected polygons with a closure flag')
            self.external_overlay = polygons
            self.publish_overlay()
        except (ValueError, RecursionError):
            self.get_logger().warning('Invalid map overlay JSON')

    def receive_recording(self, msg):
        """Retain up to 5,000 finite recording points for the app overlay."""
        self.recording_overlay = [
            {'x': pose.pose.position.x, 'y': pose.pose.position.y}
            for pose in msg.poses
            if math.isfinite(pose.pose.position.x) and math.isfinite(pose.pose.position.y)
        ][:5000]
        self.publish_overlay()

    def receive_plan(self, msg):
        """Cache plan segments for path overlays and confirmed progress estimates."""
        try:
            plan = decode(msg.data)
            if (isinstance(plan, dict) and isinstance(plan.get('segments'), list)
                    and all(isinstance(item.get('points'), list) for item in plan['segments'])):
                self.active_plan = plan
                self.publish_overlay()
        except (ValueError, RecursionError, AttributeError):
            self.get_logger().warning('Invalid active plan JSON')

    def publish_overlay(self):
        """Combine external polygons, sampled coverage paths and the active recording."""
        def polygon(points, color):
            """Format an open polyline in the app's map overlay schema."""
            return {'poly': points, 'is_closed': False, 'line_width': 0.06, 'color': color}

        polygons = list(self.external_overlay)
        segments = self.active_plan['segments'] if self.active_plan else []
        # Preserve path order and endpoints when reducing the plan to app coordinates.
        remaining = 12000
        for segment in segments:
            points = segment['points']
            if remaining < 2:
                break
            if len(points) < 2:
                continue
            step = max(1, math.ceil(len(points) / min(1500, remaining - 1)))
            kept = [*points[::step], points[-1]] if (len(points) - 1) % step else points[::step]
            try:
                line = [{'x': float(x), 'y': float(y)} for x, y in kept
                        if math.isfinite(float(x)) and math.isfinite(float(y))]
            except (ValueError, TypeError, OverflowError):
                continue
            if len(line) > 1:
                remaining -= len(line)
                polygons.append(polygon(line, 'blue' if segment.get('kind') == 'cut' else 'gray'))
        if len(self.recording_overlay) > 1:
            polygons.append(polygon(self.recording_overlay, 'green'))
        overlay = {'polygons': polygons}
        self.publish_json('map_overlay/json', overlay, retained=True)

    def manual_permitted(self, now):
        """Require fresh recording state and online, drive-ready hardware free of emergency."""
        mission = self.fresh(self.mission, now)
        hardware = self.fresh(self.hardware, now)
        return bool(mission and mission.state == 'Recording' and hardware and hardware.online
                    and hardware.drive_ready and hardware.emergency_known
                    and not hardware.emergency_active and not hardware.emergency_latched)

    def velocity(self, linear, angular):
        """Publish a stamped base_link command in metres per second and radians per second."""
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x, msg.twist.angular.z = float(linear), float(angular)
        self.manual.publish(msg)

    def stop_motion(self):
        """Clear an active manual override and issue one zero velocity command."""
        if self.motion:
            self.motion = None
            self.sim_twist = None
            self.velocity(0, 0)

    def teleoperate(self, packet, now):
        """Decode a joystick frame and submit valid axes to the manual input checks."""
        try:
            speed, turn = parse_teleop(packet.payload)
        except ValueError:
            return
        self.manual_input(packet, now, speed, turn)

    def manual_input(self, packet, now, speed, turn):
        """Require a fresh neutral sample from the same source before accepting motion."""
        if (packet.source.read_only or packet.retained or packet.duplicate or now - packet.received > self.deadman_seconds
                or not self.manual_permitted(now) or packet.received < self.manual_ready_at):
            return False
        source = (packet.source, packet.generation, packet.topic)
        if self.motion and self.motion[0] != source:
            return False
        if speed == turn == 0:
            if self.motion:
                self.stop_motion()
            elif self.neutral_generation != source:
                self.velocity(0, 0)
            self.neutral_generation = source
            return True
        if self.neutral_generation != source:
            # A repeated held input cannot stand in for the operator releasing
            # the joystick after reconnect, expiry or a state transition.
            return False
        if (packet.topic == 'teleop' and self.motion
                and packet.received - self.motion[1] < TELEOP_MIN_PERIOD):
            return False
        ratio = max(1.0, abs(speed) / self.manual_linear_limit, abs(turn) / self.manual_turn_limit)
        speed, turn = speed / ratio, turn / ratio
        self.motion = (source, packet.received)
        self.sim_twist = (speed, turn) if packet.topic == 'rpc/request' else None
        self.velocity(speed, turn)
        return True

    def map_changed(self, msg):
        """Request an immediate map refresh and clear cached data on an empty update."""
        self.map_refresh = 0
        if not msg.data:
            self.clear_map()

    def clear_map(self):
        """Invalidate cached map and heatmap state and clear the retained map publication."""
        self.map_document, self.map_revision = None, ''
        self.heatmaps.set_map(None, '')
        self.publish('map/json', b'', retained=True)

    def refresh_map(self, now):
        """Poll the map service at a bounded rate with at most one read outstanding."""
        if self.map_reading or now < self.map_refresh:
            return
        self.map_refresh = now + 2.0
        if not self.map_get.service_is_ready():
            self.clear_map()
            return
        self.map_reading = True

        def done(reply, error):
            """Update the revision, display map and heatmap bounds together or clear them."""
            self.map_reading = False
            if error or not reply.success:
                self.clear_map()
                return
            try:
                doc = decode(reply.map_json)
                if not isinstance(doc['areas'], list) or not isinstance(doc['docking_stations'], list):
                    raise ValueError('Expected vector map lists')
                shown = {**doc, 'datum': self.datum} if self.datum and 'datum' not in doc else doc
                self.publish_json('map/json', shown, retained=True)
                self.heatmaps.set_map(doc, reply.revision)
                self.map_document, self.map_revision = doc, reply.revision
            except (ValueError, KeyError, TypeError, RecursionError):
                self.clear_map()
                self.get_logger().warning('Map service returned invalid vector JSON')

        self.rpc.call(self.map_get, GetMap.Request(), done)

    def mission_command(self, command, argument, request_id, expected_revision, done):
        """Forward an allowed command against the current mission revision."""
        mission = self.fresh(self.mission, time.monotonic())
        if mission is None or not self.command_client.service_is_ready():
            raise RpcError(-32001, 'Mission state or command service is unavailable',
                           {'reason_code': 'MISSION_UNAVAILABLE'})
        if expected_revision is not None and expected_revision != mission.revision:
            raise RpcError(-32002, 'Mission state has changed',
                           {'reason_code': 'STALE_REVISION', 'revision': mission.revision})
        if command not in mission.allowed_commands:
            reason = dict(item.split('=', 1) for item in mission.command_rejections
                          if '=' in item).get(command, 'COMMAND_UNAVAILABLE')
            raise RpcError(-32002, 'Mission command is unavailable',
                           {'reason_code': reason, 'revision': mission.revision})
        request = MissionCommand.Request(command=command, argument=argument, request_id=request_id,
                                         check_revision=True, expected_revision=mission.revision)
        self.rpc.call(self.command_client, request, done)

    def ha_action(self, packet, now):
        """Debounce fresh Home Assistant action edges and submit allowed mission commands."""
        if packet.retained or packet.duplicate or now - packet.received > COMMAND_SECONDS:
            return
        try:
            action = HA_ACTION_BY_ID.get(packet.payload.decode())
        except UnicodeError:
            return
        mission = self.fresh(self.mission, now)
        if not action or not ha_action_enabled(action, mission):
            return
        previous = self.ha_edges.get(action.id)
        # Picking another point does not change the mission revision.
        repeatable = action.command == 'SampleRecording'
        if previous is not None and (now - previous[0] < (0.25 if repeatable else 0.8)
                                     or (not repeatable and previous[1] == mission.revision)):
            return
        self.ha_edges[action.id] = (now, mission.revision)
        try:
            self.mission_command(action.command, action.argument, 'mqtt-ha:' + uuid.uuid4().hex,
                                 mission.revision, lambda reply, error: None)
        except RpcError:
            pass

    def event(self, kind, **attributes):
        """Publish a timestamped event even if local history storage fails."""
        try:
            event = self.history.event(kind, attributes)
        except sqlite3.Error:
            now = time.time()
            event = {'id': uuid.uuid4().hex, 't': now, 'type': kind, **attributes}
        self.publish_json('events/json', event)

    @staticmethod
    def pose_data(pose, localization):
        """Build the app pose in metres and radians, using covariance as an accuracy fallback."""
        initial = {'x': 0.0, 'y': 0.0, 'heading': 0.0, 'pos_accuracy': 0.0,
                   'heading_accuracy': 0.0, 'heading_valid': 0}
        if pose is None:
            return initial
        p, q = pose.pose.pose.position, pose.pose.pose.orientation
        covariance = pose.pose.covariance
        xy_cov = max(covariance[0], covariance[7], 0)
        yaw_cov = max(covariance[35], 0)
        accuracy = measured_accuracy(localization)
        return {'x': p.x, 'y': p.y,
                'heading': math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
                'pos_accuracy': accuracy if accuracy is not None else (math.sqrt(xy_cov) if math.isfinite(xy_cov) else 0.0),
                'heading_accuracy': math.sqrt(yaw_cov) if math.isfinite(yaw_cov) else 0.0,
                'heading_valid': int(bool(localization and localization.heading_valid))}

    def outing_attributes(self, mission):
        """Attach the stored outing session only to the matching mission, job and sequence."""
        if mission and (mission.session_id, mission.outing_job_id, mission.outing_sequence) == self.outing_identity:
            return {'job_id': mission.outing_job_id or mission.job_id, 'session_id': self.outing_session}
        return {'job_id': mission.job_id if mission else '', 'session_id': ''}

    def event_coordinates(self, now):
        """Include event coordinates only for a fresh pose with a valid position."""
        pose = self.fresh(self.pose, now)
        localization = self.fresh(self.location, now)
        if not (pose and localization and localization.position_valid):
            return {}
        position = pose.pose.pose.position
        return {'x': position.x, 'y': position.y}

    def report(self, now):
        """Publish app snapshots, sensor data and connection status and record state changes."""
        mission = self.fresh(self.mission, now)
        hardware = self.fresh(self.hardware, now)
        localization = self.fresh(self.location, now)
        pose = self.fresh(self.pose, now)
        battery = self.fresh(self.battery, now)
        fresh_position = bool(pose and localization and localization.position_valid)
        online = bool(mission and hardware and hardware.online)
        if mission is None:
            availability = 'MISSION_UNAVAILABLE'
        elif not hardware or not hardware.online:
            availability = hardware.fault_code if hardware and hardware.fault_code else 'HARDWARE_STATUS_STALE'
        else:
            availability = 'ONLINE'
        state = app_state(mission)
        # Keep the last pose for display. Only a fresh, qualified position may
        # contribute to history, heatmaps and georeferenced events.
        pose_view = self.pose_data(self.pose.message, localization if pose else None)
        estop = self.hardware.message
        telemetry = self.fresh(self.telemetry, now)
        rpm = blade_rpm(hardware, telemetry)
        blades = rpm is not None and abs(rpm) > 1
        attributes = {**self.outing_attributes(mission), 'blades': blades}
        effective_limit = (self.owner.live or {}).get(GPS_ACCURACY, self.position_accuracy_limit)
        accuracy = measured_accuracy(localization)
        gps_qualified = (fresh_position and localization.heading_valid and accuracy is not None
                         and accuracy < effective_limit)
        gps_quality = 1.0 - accuracy / effective_limit if gps_qualified else 0.0
        percent = battery.percentage if battery and math.isfinite(battery.percentage) else -1
        area_index = mission.current_area if mission else -1
        progress = 0.0
        if mission and self.active_plan and mission.plan_id == self.active_plan.get('plan_id'):
            segments = self.active_plan['segments']
            if 0 <= mission.segment_index < len(segments):
                samples = max(1, len(segments[mission.segment_index]['points']) - 1)
                progress = min(1.0, (mission.segment_index + mission.confirmed_index / samples) / len(segments))
        robot_state = {
            'battery_percentage': min(1.0, max(0.0, percent)), 'battery_known': percent >= 0,
            'gps_percentage': gps_quality, 'current_action_progress': progress,
            'current_state': state, 'current_sub_state': mission.substate if mission else '',
            'current_area': area_index, 'current_path': mission.segment_index if mission and mission.plan_id else -1,
            'current_path_index': mission.confirmed_index if mission and mission.plan_id else -1,
            'emergency': int(bool(estop and (estop.emergency_active or estop.emergency_latched))),
            'emergency_known': bool(hardware and hardware.emergency_known),
            'is_charging': int(bool(hardware and hardware.charging)),
            'rain_detected': int(bool(hardware and hardware.rain)), 'pose': pose_view,
            'available': online, 'position_available': fresh_position,
            'blade_off_test': int(bool(mission and mission.blade_off_test)),
        }
        snapshot = {
            'schema_version': 1, 'available': online, 'availability_reason': availability,
            'mission': ({
                'state': mission.state, 'substate': mission.substate, 'revision': mission.revision,
                'reason_code': mission.reason_code, 'detail': mission.detail,
                'allowed_commands': list(mission.allowed_commands),
                'command_rejections': list(mission.command_rejections), 'job_id': mission.job_id,
                'session_id': mission.session_id, 'request_id': mission.request_id, 'area_id': mission.area_id,
                'plan_id': mission.plan_id, 'segment_index': mission.segment_index,
                'confirmed_index': mission.confirmed_index, 'blade_off_test': mission.blade_off_test,
                'current_area': area_index, 'recording_collecting': mission.recording_collecting,
                'recording_automatic': mission.recording_automatic,
            } if mission else None),
            'robot_state': robot_state, 'map_revision': self.map_revision or None,
            'hardware': {'online': bool(hardware and hardware.online),
                         'reason_code': hardware.fault_code if hardware else 'HARDWARE_STATUS_STALE',
                         'session_id': hardware.session_id if hardware else '',
                         'drive_ready': bool(hardware and hardware.drive_ready),
                         'blade_feedback_valid': bool(hardware and hardware.blade_feedback_valid),
                         'dock_contact': bool(hardware and hardware.dock_contact),
                         'emergency_reason': hardware.emergency_reason if hardware else ''},
            'localization': {'position_valid': fresh_position,
                             'heading_valid': bool(localization and localization.heading_valid),
                             'reason_code': localization.fault_code if localization else 'LOCALIZATION_STALE'},
        }
        self.publish('availability', 'online' if online else 'offline', retained=True)
        self.publish_json('mission/state/json', snapshot, retained=True)
        self.publish_json('robot_state/json', robot_state)
        if self.simulation:
            self.simulation.report()
        actions = [{'action_id': action.id, 'action_name': action.label,
                    'enabled': ha_action_enabled(action, mission)} for action in HA_ACTIONS]
        self.publish('actions/json', encode(actions), retained=True, local_only=True)
        if len(self.brokers) > 1:
            owner_actions = ([{**action, 'enabled': False} for action in actions]
                             if self.brokers[1].read_only else actions)
            self.publish('actions/json', encode(owner_actions), retained=True, owner_only=True)
        if fresh_position:
            position = {axis: pose_view[axis] for axis in ('x', 'y', 'heading')}
            try:
                self.history.point(position['x'], position['y'], attributes)
            except sqlite3.Error:
                self.get_logger().warning('Could not write position history', throttle_duration_sec=10)
            self.publish_json('position/json', {**position, 'attributes': attributes})
        self.sensors.report(now, hardware, telemetry, battery, localization,
                            pose_view if fresh_position else None, rpm)
        # Record changes once per outing, including the first observation of a new job.
        changes = {'STATE': {'state': state, 'blade_off_test': bool(robot_state['blade_off_test'])}, 'GPS': {'available': gps_qualified},
                   'EMERGENCY': {'active': bool(robot_state['emergency']), 'known': robot_state['emergency_known']},
                   'BLADES': {'enabled': blades}, 'MISSION_REASON': {'reason_code': availability,
                   'mission_reason': mission.reason_code if mission else ''}}
        if mission and mission.area_id and attributes['session_id']:
            areas = self.map_document['areas'] if self.map_document else []
            name = next((area.get('properties', {}).get('name') for area in areas if area['id'] == mission.area_id), None)
            changes['AREA'] = {'area_id': mission.area_id, 'area_name': name or mission.area_id}
        else:
            self.last_events.pop('AREA', None)
        coordinates = self.event_coordinates(now)
        for kind, detail in changes.items():
            value = (detail, attributes['job_id'], attributes['session_id'])
            if self.last_events.get(kind) != value:
                self.event(kind, **detail, **coordinates, job_id=attributes['job_id'], session_id=attributes['session_id'])
                self.last_events[kind] = value
        gateway_status = {
            'schema': 1, 'schema_version': 1, 'stamp_unix': time.time(),
            'availability': online, 'reason_code': availability,
            'local_connected': self.local.connected,
            'owner_connected': len(self.brokers) > 1 and self.brokers[1].connected,
            'local_connection_issue': self.local.connection_issue,
            'owner_connection_issue': self.brokers[1].connection_issue if len(self.brokers) > 1 else '',
            'owner_read_only': len(self.brokers) > 1 and self.brokers[1].read_only,
        }
        self.status.publish(String(data=encode(gateway_status)))

    def tick(self):
        """Expire stale work, process a bounded input batch and retry retained publications."""
        now = time.monotonic()
        reconnected = [broker for broker in self.brokers if broker.connected and
                       self.broker_generation.get(broker) != broker.generation]
        if self.neutral_generation:
            source, generation, _ = self.neutral_generation
            expired = self.motion and now - self.motion[1] >= self.deadman_seconds
            if expired or not source.valid(generation) or not self.manual_permitted(now):
                self.stop_motion()
                self.neutral_generation = None
        self.rpc.expire(now)
        self.owner.tick()
        self.preview.expire(now)
        for _ in range(16):
            try:
                packet = self.ingress.get_nowait()
            except queue.Empty:
                break
            if not packet.source.valid(packet.generation):
                continue
            if packet.topic == 'action':
                self.ha_action(packet, now)
            elif packet.topic == 'teleop':
                self.teleoperate(packet, now)
            elif now - packet.received <= COMMAND_SECONDS:
                self.rpc.request(packet)
        if self.simulation:
            self.simulation.tick(now)
        self.refresh_map(now)
        if reconnected or now - self.last_state_report >= 0.5:
            self.report(now)
            self.last_state_report = now
        for broker in reconnected:
            self.broker_generation[broker] = broker.generation
            self.retained_pending.update(key for key in self.retained if key[0] is broker)
        for key in tuple(self.retained_pending):
            target, topic = key
            if target.publish(topic, self.retained[key], True):
                self.retained_pending.remove(key)


def main(args=None):
    """Spin the MQTT gateway and release broker and ROS resources on shutdown."""
    rclpy.init(args=args)
    node = None
    try:
        node = Gateway()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        rclpy.try_shutdown()
