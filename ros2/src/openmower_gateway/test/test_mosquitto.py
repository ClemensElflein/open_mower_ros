import json
import os
from pathlib import Path
import queue
import shutil
import socket
import sqlite3
import subprocess
import sys
import time

import paho.mqtt.client as mqtt
import pytest
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TwistStamped
from openmower_gateway.msg import RpcRequest, RpcResponse, SensorReading
from openmower_gateway.srv import RegisterMethods
from openmower_interfaces.action import PlanCoverage
from openmower_interfaces.msg import (
    ChargerTelemetry, CoverageSegment, EscTelemetry, HardwareStatus, HardwareTelemetry, LocalizationStatus, MissionState,
)
from openmower_interfaces.srv import DisplaceSimulation, GetMap, MissionCommand, SaveMap, SetSimulationVoltage
from rclpy.action import ActionServer
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

from openmower_gateway_runtime.node import Gateway, LATCHED

#: BSON joystick frame with both axes centered.
TELEOP_NEUTRAL = bytes.fromhex('15000000107678000000000010767a000000000000')
#: Fractional forward and turn inputs encoded as BSON doubles.
TELEOP_MOVE = bytes.fromhex('1d00000001767800000000000000e03f01767a00000000000000e8bf00')
#: Full forward and negative turn inputs encoded as BSON integers.
TELEOP_FULL = bytes.fromhex('15000000107678000100000010767a00ffffffff00')


def available_port():
    """Ask the loopback interface for an ephemeral test port."""
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        return sock.getsockname()[1]


class Broker:
    """Own a loopback Mosquitto process that the test can stop and restart."""

    def __init__(self, path, port, extra=None):
        """Write an isolated broker configuration and start Mosquitto."""
        self.path = path
        self.port = port
        self.path.write_text(f'listener {port} 127.0.0.1\n' +
                             (extra if extra is not None else 'allow_anonymous true\n'))
        self.process = None
        self.start()

    def start(self):
        """Wait for the broker to accept loopback connections."""
        self.process = subprocess.Popen(['mosquitto', '-c', str(self.path)],
                                        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        deadline = time.monotonic() + 4
        while time.monotonic() < deadline:
            try:
                with socket.create_connection(('127.0.0.1', self.port), timeout=0.1):
                    return
            except OSError:
                time.sleep(0.02)
        raise AssertionError('Mosquitto did not start')

    def stop(self):
        """Terminate the broker and wait for the listener to close."""
        if self.process is not None:
            self.process.terminate()
            self.process.wait(timeout=4)
            self.process = None


class Mqtt:
    """Collect broker replies independently for each test client and topic prefix."""

    def __init__(self, port, prefix='', credentials=None):
        """Connect a test MQTT client and collect incoming messages in arrival order."""
        self.prefix = prefix
        self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, protocol=mqtt.MQTTv311)
        if credentials:
            self.client.username_pw_set(*credentials)
        self.messages = queue.Queue()
        self.backlog = []
        self.client.on_connect = lambda client, *args: client.subscribe(prefix + '#', qos=1)
        self.client.on_message = lambda _client, _userdata, msg: self.messages.put(msg)
        self.client.connect('127.0.0.1', port)
        self.client.loop_start()

    def send(self, topic, payload, retain=False, *, qos=1):
        """Publish under the mower prefix and wait for local transmission."""
        result = self.client.publish(self.prefix + topic, payload, qos=qos, retain=retain)
        result.wait_for_publish(timeout=1)
        assert result.is_published()

    def rpc(self, method, request_id, params=None, retain=False, private=False):
        """Send a JSON-RPC request on the public or private owner channel."""
        request = {'jsonrpc': '2.0', 'id': request_id, 'method': method}
        if params is not None:
            request['params'] = params
        self.send('owner/rpc/request' if private else 'rpc/request', json.dumps(request), retain=retain)

    def close(self):
        """Disconnect the client and stop its network thread."""
        self.client.disconnect()
        self.client.loop_stop()


class Mower(Node):
    """Stand in for the mission, map and hardware nodes behind a real gateway."""

    def __init__(self):
        """Expose the ROS mission, hardware and map interfaces used by the gateway."""
        super().__init__('openmower_mission')
        self.state = 'Ready'
        self.allowed = ['StartMowing', 'Dock']
        self.revision = 42
        self.commands = []
        self.moves = []
        self.saved_revision = 'r1'
        self.document = {'areas': [{'id': 'lawn', 'outline': [
            {'x': 0, 'y': 0}, {'x': 5, 'y': 0}, {'x': 5, 'y': 5}, {'x': 0, 'y': 5},
        ], 'properties': {'type': 'mow'}}], 'docking_stations': [], 'custom': {'preserved': True}}
        self.declare_parameters('', [
            ('mowing_distance', 0.18), ('outline_offset', 0.0), ('outline_count', 1),
            ('outline_overlap_count', 0), ('skip_area_outline', False), ('skip_obstacle_outlines', False),
            ('skip_fill', False), ('allow_reverse', False), ('allow_pivot', True), ('min_turn_radius', 0.0),
            ('cut_width', 0.22), ('clearance_radius', 0.38), ('fill', 'linear'), ('mow_angle_degrees', 0.0),
            ('mow_angle_increment_degrees', 0.0), ('tracking_corridor', 0.13), ('endpoint_tolerance', 0.12),
            ('mow_angle_offset_is_absolute', False),
        ])
        self.preview_goals = []
        self.sim_requests = []
        self.voltage = 26.0
        self.blade_off = False
        self.process_id = 'test-session'
        self.job_id = 'test-job'
        self.outing_job_id = ''
        self.outing_sequence = 0
        self.pose_x = 2.0
        self.blade_rpm = 100.0
        self.blade_feedback_valid = True
        self.accuracy = 0.1
        self.reason_code = ''
        self.area_id = ''
        self.stop_active = False
        self.stop_latched = False
        self.battery_low = False
        self.telemetry_online = True
        self.supply_custom_sensor = False
        self.movement = self.create_publisher(Bool, 'simulation/movement_allowed', LATCHED)
        self.movement.publish(Bool(data=True))
        self.telemetry = self.create_publisher(HardwareTelemetry, 'hardware/telemetry', LATCHED)
        self.sensor = self.create_publisher(SensorReading, 'sensors/readings', qos_profile_sensor_data)
        self.create_service(SetBool, 'simulation/stop', self.sim_stop)
        self.create_service(SetSimulationVoltage, 'simulation/set_battery_voltage', self.sim_voltage)
        self.create_service(DisplaceSimulation, 'simulation/displace', self.sim_displace)
        self.create_service(Trigger, 'simulation/move_to_dock', self.sim_dock)
        self.action = ActionServer(self, PlanCoverage, 'coverage/plan', self.plan)
        self.preview_action = ActionServer(self, PlanCoverage, 'coverage/providers/slic3r', self.plan)
        self.create_service(SetBool, 'simulation/stuck', self.sim_stuck)
        self.pub = self.create_publisher(MissionState, 'mission/state', LATCHED)
        self.hw = self.create_publisher(HardwareStatus, 'hardware/status', qos_profile_sensor_data)
        self.loc = self.create_publisher(LocalizationStatus, 'localization/status', 10)
        self.pose = self.create_publisher(PoseWithCovarianceStamped, 'localization/pose', 10)
        self.battery = self.create_publisher(BatteryState, 'hardware/battery', qos_profile_sensor_data)
        self.create_subscription(TwistStamped, 'cmd_vel_manual', self.moves.append, qos_profile_sensor_data)
        self.create_service(MissionCommand, 'mission/command', self.command)
        self.create_service(GetMap, 'map/get', self.get_map)
        self.create_service(SaveMap, 'map/save', self.save_map)
        self.rpc = self.create_publisher(RpcResponse, 'xbot/rpc/response', 20)
        self.create_subscription(RpcRequest, 'xbot/rpc/request', self.provider, 20)
        self.register = self.create_client(RegisterMethods, 'xbot/rpc/register')
        self.timer = self.create_timer(0.05, self.tick)

    def sim_stuck(self, request, response):
        """Record the fault request and publish the resulting movement permission."""
        self.sim_requests.append(request.data)
        self.movement.publish(Bool(data=not request.data))
        response.success = True
        return response

    def sim_stop(self, request, response):
        """Update the stop input and keep the emergency latched after release."""
        self.stop_active = request.data
        self.stop_latched |= request.data
        response.success = True
        return response

    def sim_voltage(self, request, response):
        """Set the voltage for the next battery sample."""
        self.voltage = request.voltage
        response.success = True
        return response

    def sim_displace(self, request, response):
        """Capture the requested displacement and heading change."""
        self.sim_requests.append((request.dx, request.dy, request.dheading))
        response.success = True
        return response

    def sim_dock(self, _request, response):
        """Record a request to place the simulated mower at the dock."""
        self.sim_requests.append('dock')
        response.success = True
        return response

    def publish_telemetry(self, stamp):
        """Publish enabled controller and custom sensor samples with one timestamp."""
        if self.telemetry_online:
            observation = HardwareTelemetry(
                charger=ChargerTelemetry(available=True, status='Charging', charge_voltage=31.5, charge_current=0.5),
                left_esc=EscTelemetry(temperature_pcb=41.0), right_esc=EscTelemetry(temperature_pcb=42.0),
                mower_esc=EscTelemetry(temperature_pcb=45.0, temperature_motor=50.0, current=1.5, rpm=self.blade_rpm),
                emergency_reason_valid=True, emergency_reason_mask=int(self.stop_latched) | (4 if self.stop_active else 0),
            )
            observation.header.stamp = stamp
            self.telemetry.publish(observation)
        if self.supply_custom_sensor:
            custom = SensorReading(sensor_id='soil_moisture', sensor_name='Soil moisture', unit='%',
                                   value_type=SensorReading.DOUBLE, value_description='PERCENT',
                                   numeric_value=46.5, has_min_max=True, min_value=0.0, max_value=100.0)
            custom.header.stamp = stamp
            self.sensor.publish(custom)

    def plan(self, handle):
        """Save the preview request and return a fixed outline segment."""
        self.preview_goals.append(handle.request)
        segment = CoverageSegment(outline_classification=CoverageSegment.OUTLINE)
        for x, y in ((1.0, 1.0), (1.5, 1.0), (2.0, 1.0), (2.0, 2.0)):
            pose = PoseStamped()
            pose.pose.position.x, pose.pose.position.y = x, y
            segment.path.poses.append(pose)
        handle.succeed()
        return PlanCoverage.Result(success=True, plan_id='preview:test', segments=[segment])

    def tick(self):
        """Publish a consistent set of mission, hardware and position observations."""
        stamp = self.get_clock().now().to_msg()
        msg = MissionState(state=self.state, revision=self.revision, allowed_commands=self.allowed,
                           command_rejections=['AcknowledgeEmergency=EMERGENCY_CAUSE_NOT_CLEAR'],
                           job_id=self.job_id, session_id=self.process_id, blade_off_test=self.blade_off, current_area=0,
                           outing_job_id=self.outing_job_id, outing_sequence=self.outing_sequence,
                           reason_code=self.reason_code, area_id=self.area_id)
        msg.header.stamp = stamp
        if hasattr(msg, 'angle_offset_radians'):
            msg.angle_offset_radians = 0.25
        self.pub.publish(msg)
        hw = HardwareStatus(online=True, emergency_known=True, drive_ready=True, rain=True,
                            charging=True, dock_contact=True, blade_feedback_valid=self.blade_feedback_valid,
                            blade_rpm=self.blade_rpm, battery_low=self.battery_low,
                            emergency_active=self.stop_active, emergency_latched=self.stop_latched)
        hw.header.stamp = stamp
        self.hw.publish(hw)
        self.publish_telemetry(stamp)
        loc = LocalizationStatus(position_valid=True, heading_valid=True, position_accuracy=self.accuracy)
        loc.header.stamp = stamp
        self.loc.publish(loc)
        pose = PoseWithCovarianceStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = 'map'
        pose.pose.pose.position.x = self.pose_x
        pose.pose.pose.position.y = 4.0
        pose.pose.pose.orientation.w = 1.0
        self.pose.publish(pose)
        battery = BatteryState(percentage=0.75, voltage=self.voltage, current=0.5)
        battery.header.stamp = stamp
        self.battery.publish(battery)

    def command(self, req, res):
        """Record the request and apply the fixture's command acceptance rules."""
        self.commands.append(req)
        res.accepted = req.check_revision and req.expected_revision == self.revision
        res.revision = self.revision
        res.reason_code = 'OK'
        return res

    def get_map(self, _req, res):
        """Return the current map document with its revision."""
        res.success, res.revision, res.map_json = True, self.saved_revision, json.dumps(self.document)
        return res

    def save_map(self, req, res):
        """Accept a replacement only if the expected revision matches."""
        if req.expected_revision == self.saved_revision:
            self.saved_revision = 'r2'
            self.document = json.loads(req.map_json)
            res.success = True
        else:
            res.reason = 'map changed'
        res.revision = self.saved_revision
        return res

    def provider(self, msg):
        """Reply on the ROS RPC channel using the caller's correlation fields."""
        self.rpc.publish(RpcResponse(node_id=msg.node_id, call_id=msg.call_id, result=msg.params))


@pytest.mark.skipif(shutil.which('mosquitto') is None, reason='Mosquitto executable required')
def test_leaf_brokers_publish_state_and_guard_ros_commands(tmp_path):
    """Check broker state, command permissions and the ROS effects of client actions."""
    port, owner_port = available_port(), available_port()
    local_broker, owner_broker = Broker(tmp_path / 'local.conf', port), Broker(tmp_path / 'owner.conf', owner_port)
    local, owner = Mqtt(port), Mqtt(owner_port, 'garden/')
    # Existing broker contents should never drive a new gateway session.
    owner.send('action', 'mower_logic:idle/start_mowing', retain=True)
    rclpy.init(args=['--ros-args', '-p', f'mqtt_port:={port}', '-p', f'history_path:={tmp_path / "test.sqlite3"}',
                     '-p', 'external_mqtt_enabled:=true', '-p', 'external_mqtt_host:=127.0.0.1',
                     '-p', f'external_mqtt_port:={owner_port}', '-p', 'external_mqtt_topic_prefix:=garden',
                     '-p', 'datum_set:=true', '-p', 'datum_lat:=48.0', '-p', 'datum_long:=11.0',
                     '-p', 'simulation_enabled:=true', '-p', 'deadman_seconds:=0.5',
                     '-p', 'heatmap_sensor_ids:=om_v_battery,soil_moisture,missing_sensor'])
    executor = SingleThreadedExecutor()
    gateway, fixture = Gateway(), Mower()
    fixture.document['docking_stations'] = [
        {'id': 'dock', 'position': {'x': 1, 'y': 2}, 'heading': 0, 'properties': {'serial': 42}},
    ]
    fixture.document['areas'][0]['properties'].update(custom={'x': 7, 'extra': True}, name='Front lawn')
    executor.add_node(gateway)
    executor.add_node(fixture)

    def spin_until(condition, seconds=5):
        """Process ROS work until a condition returns a value or times out."""
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.025)
            if result := condition():
                return result
        raise AssertionError('condition not reached')

    def pump(seconds):
        """Service ROS callbacks for a fixed interval in seconds."""
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.025)

    def message(client, topic, predicate=lambda _msg: True):
        """Wait for a matching packet without discarding unrelated messages."""
        def receive():
            """Move queued packets into the backlog and remove only the first match."""
            while not client.messages.empty():
                client.backlog.append(client.messages.get_nowait())
            for index, msg in enumerate(client.backlog):
                if msg.topic == client.prefix + topic and predicate(msg):
                    return client.backlog.pop(index)
            return None
        return spin_until(receive)

    def reply(client, request_id):
        """Decode the response for a specific JSON-RPC identifier."""
        return json.loads(message(client, 'rpc/response',
                                  lambda msg: json.loads(msg.payload)['id'] == request_id).payload)

    try:
        started = message(owner, 'robot_state/json', lambda msg: all(
            json.loads(msg.payload)[field] for field in ('available', 'position_available', 'battery_known')
        ))
        state = json.loads(started.payload)
        assert state['current_state'] == 'IDLE'
        assert (state['battery_percentage'], state['rain_detected'], state['is_charging']) == (0.75, 1, 1)
        assert state['pose']['x'] == 2 and state['pose']['y'] == 4
        assert state['gps_percentage'] == pytest.approx(0.5)
        assert not started.retain
        assert not fixture.commands
        def has_start(msg):
            """Check whether the published action list offers a mowing start."""
            return any(row['action_id'] == 'mower_logic:idle/start_mowing' and row['enabled']
                       for row in json.loads(msg.payload))

        message(owner, 'actions/json', has_start)
        sensor_json = json.loads(message(local, 'sensor_infos/json').payload)
        assert sensor_json[0]['min_value'] == 0 and sensor_json[0]['has_min_max'] is False
        overlay_pub = fixture.create_publisher(String, 'map/overlay/json', LATCHED)
        points = [{'x': 1.0, 'y': 2.0}, {'x': 2.0, 'y': 3.0}, {'x': 3.0, 'y': 2.0}]
        integer_points = [{axis: int(value) for axis, value in point.items()} for point in reversed(points)]
        polygons = [
            {'poly': points, 'line_width': 0.06, 'color': 'green', 'is_closed': False},
            {'poly': integer_points, 'line_width': 1, 'color': 'green', 'is_closed': True},
        ]
        overlay_pub.publish(String(data=json.dumps({'polygons': polygons})))
        overlay = message(local, 'map_overlay/json', lambda msg: len(json.loads(msg.payload)['polygons']) == 2)
        published = json.loads(overlay.payload)['polygons']
        assert published[0]['is_closed'] is False and published[1]['is_closed'] is True
        assert type(published[1]['line_width']) is int and type(published[1]['poly'][0]['x']) is int
        saved_map = json.loads(message(owner, 'map/json', lambda msg: bool(msg.payload)).payload)
        assert type(saved_map['areas'][0]['outline'][0]['x']) is int
        assert type(saved_map['docking_stations'][0]['position']['y']) is int
        assert type(saved_map['docking_stations'][0]['heading']) is int
        assert saved_map['areas'][0]['properties']['custom'] == {'x': 7, 'extra': True}
        assert saved_map['docking_stations'][0]['properties']['serial'] == 42
        late = Mqtt(owner_port, 'garden/')
        try:
            assert message(late, 'actions/json', has_start).retain
            latest = message(late, 'mission/state/json')
            assert latest.retain and json.loads(latest.payload)['mission']['revision'] == 42
            assert message(late, 'map/json').retain
            version = message(late, 'version/json')
            assert version.retain and json.loads(version.payload)['version'] == 'ros2'
        finally:
            late.close()
        assert json.loads(message(local, 'version/json').payload)['version'] == 'ros2'
        assert float(message(owner, 'sensors/om_v_battery/data').payload) == 26.0
        assert float(message(local, 'sensors/om_mow_motor_rpm/data').payload) == 100.0
        owner.rpc('mission.command', 'blocked-retain', {'command': 'StartMowing'}, retain=True)
        assert reply(owner, 'blocked-retain')['error']['code'] == -32003
        owner.rpc('mission.command', 'bad-action', {'command': 'AcknowledgeEmergency'})
        assert reply(owner, 'bad-action')['error']['data']['reason_code'] == 'EMERGENCY_CAUSE_NOT_CLEAR'
        assert not fixture.commands
        owner.rpc('mission.command', 'assert-id', {'command': 'StartMowing', 'expected_revision': 42})
        assert reply(owner, 'assert-id')['result']['accepted']
        local.rpc('mission.command', 'assert-id', {'command': 'StartMowing'})
        assert reply(local, 'assert-id')['error']['code'] == -32003
        assert len(fixture.commands) == 1
        assert fixture.commands[0].request_id == 'mqtt:assert-id'

        owner.send('action', 'mower_logic:idle/start_mowing')
        spin_until(lambda: len(fixture.commands) == 2)
        owner.send('action', 'mower_logic:idle/start_mowing')
        pump(0.2)
        assert len(fixture.commands) == 2
        owner.send('action', 'mower_logic:mowing/abort_mowing')
        spin_until(lambda: len(fixture.commands) == 3)
        assert fixture.commands[2].command == 'Dock'

        owner.send('teleop', TELEOP_NEUTRAL)
        owner.send('teleop', TELEOP_MOVE)
        pump(0.1)
        assert not fixture.moves
        fixture.state, fixture.allowed, fixture.revision = 'Recording', [], 43
        message(owner, 'robot_state/json', lambda msg: json.loads(msg.payload)['current_state'] == 'AREA_RECORDING')
        owner.send('teleop', TELEOP_NEUTRAL, retain=True)
        owner.send('/teleop', TELEOP_NEUTRAL)
        owner.send('teleop', TELEOP_MOVE)
        pump(0.1)
        assert not fixture.moves
        # Capture the same broker frames used to exercise the ROS command path.
        teleop = []
        for payload, expected in ((TELEOP_NEUTRAL, (0.0, 0.0)), (TELEOP_MOVE, (0.5, -0.75)),
                                  (TELEOP_FULL, (0.75, -0.75))):
            move_count = len(fixture.moves)
            sent_at = time.monotonic()
            owner.send('teleop', payload, qos=0)
            received = message(owner, 'teleop', lambda msg: msg.payload == payload and msg.timestamp >= sent_at)
            teleop.append({'topic': received.topic, 'hex': received.payload.hex()})
            spin_until(lambda: any((msg.twist.linear.x, msg.twist.angular.z) == expected
                                   for msg in fixture.moves[move_count:]))
            pump(0.06)
        assert fixture.moves[-1].header.frame_id == 'base_link'
        local.send('teleop', TELEOP_NEUTRAL)
        owner.rpc('sim.twist.set', 'blocked-handoff', {'enabled': False})
        assert reply(owner, 'blocked-handoff')['error']['data']['reason_code'] == 'MANUAL_CONTROL_GUARDED'
        assert gateway.sim_twist is None
        spin_until(lambda: fixture.moves[-1].twist.linear.x == 0.0)
        owner.send('teleop', TELEOP_MOVE)
        pump(0.1)
        assert fixture.moves[-1].twist.linear.x == 0.0
        local.rpc('mowing.plan', 'preview', {'area_id': 'lawn'})
        plan = reply(local, 'preview')['result']
        assert plan['plan_id'] == 'preview:test'
        assert plan['paths'][0]['pose_index'] == [0, 2, 3]
        assert fixture.preview_goals[-1].preview_only and fixture.preview_goals[-1].map_revision == 'r1'
        assert fixture.preview_goals[-1].clearance_radius == 0.38
        assert plan['paths'][0]['is_outline'] and plan['paths'][0]['outline_known']
        if hasattr(MissionState(), 'angle_offset_radians'):
            assert plan['angle'] == pytest.approx(0.25)
        local.rpc('mowing.plan', 'draft', {'outline': [
            {'x': 0, 'y': 0}, {'x': 3, 'y': 0}, {'x': 3, 'y': 4},
        ]})
        draft = reply(local, 'draft')['result']
        assert draft['unsaved'] and draft['preview_only'] and draft['plan_id'].startswith('preview:')
        assert fixture.preview_goals[-1].map_revision.startswith('preview:')
        assert fixture.preview_goals[-1].preview_only
        fixture.set_parameters([Parameter('mow_angle_offset_is_absolute', value=True)])
        local.rpc('mowing.plan', 'absolute', {'area_id': 'lawn', 'angle': 1.7})
        absolute = reply(local, 'absolute')['result']
        assert absolute['angle'] == pytest.approx(0.25)
        owner.rpc('sim.movement.set', 'movement', {'allowed': False})
        assert reply(owner, 'movement')['result']['movement_allowed'] is False
        assert fixture.sim_requests == [True]
        owner.rpc('sim.battery.set', 'exact-battery', {'volts': 24.5})
        exact = reply(owner, 'exact-battery')['result']
        assert exact['battery_volts'] == 24.5
        if fixture_path := os.environ.get('OPENMOWER_MODERN_JSON_FIXTURE'):
            path = Path(fixture_path)
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(json.dumps({'robot_state': state, 'sim_state': exact,
                                        'map': saved_map, 'sensors': sensor_json, 'teleop': teleop}) + '\n')
        owner.rpc('sim.displace', 'displace', {'dx': 1.0, 'dheading': 0.3})
        assert not reply(owner, 'displace')['result']['twist_override']
        owner.rpc('sim.dock.move', 'dock')
        assert reply(owner, 'dock')['result']['charging']
        assert fixture.sim_requests == [True, (1.0, 0.0, 0.3), 'dock']
        owner.rpc('sim.twist.set', 'unsafe-twist', {'linear': 0.3})
        assert reply(owner, 'unsafe-twist')['error']['data']['reason_code'] == 'MANUAL_CONTROL_GUARDED'
        owner.rpc('sim.twist.set', 'neutral-twist', {'enabled': False})
        assert not reply(owner, 'neutral-twist')['result']['twist_override']
        owner.rpc('sim.twist.set', 'held-twist', {'linear': 0.2})
        assert reply(owner, 'held-twist')['result']['override_linear'] == 0.2
        spin_until(lambda: fixture.moves and fixture.moves[-1].twist.linear.x == 0.2)
        assert fixture.moves[-1].header.frame_id == 'base_link'
        spin_until(lambda: fixture.moves[-1].twist.linear.x == 0.0 and gateway.sim_twist is None)
        owner.rpc('sim.twist.set', 'expired-twist', {'linear': 0.2})
        assert reply(owner, 'expired-twist')['error']['data']['reason_code'] == 'MANUAL_CONTROL_GUARDED'
        for name, value in {'om_v_charge': 31.5, 'om_left_esc_temp': 41, 'om_right_esc_temp': 42,
                            'om_mow_esc_temp': 45, 'om_mow_motor_temp': 50, 'om_mow_motor_current': 1.5}.items():
            assert float(message(local, f'sensors/{name}/data').payload) == value
        fixture.supply_custom_sensor = True
        message(local, 'sensor_infos/json', lambda msg: any(
            row['sensor_id'] == 'soil_moisture' and row['available'] and row['has_min_max']
            for row in json.loads(msg.payload)))
        assert float(message(local, 'sensors/soil_moisture/data').payload) == 46.5
        local.rpc('heatmap.get', 'custom-heat', {'sensor_id': 'soil_moisture'})
        assert reply(local, 'custom-heat')['result']['points'][0][-1] == 46.5
        fixture.supply_custom_sensor = fixture.telemetry_online = False
        message(local, 'sensors/soil_moisture/availability', lambda msg: msg.payload == b'offline')
        message(local, 'sensors/om_mow_motor_temp/availability', lambda msg: msg.payload == b'offline')
        assert gateway.local.connected

        local.rpc('heatmap.get', 'heat', {'sensor_id': 'om_v_battery'})
        heat = reply(local, 'heat')['result']
        assert heat['frame'] == 'map' and heat['resolution'] == 0.2
        assert heat['points'][0][-1] == 24.5
        local.rpc('map.get', 'read-map')
        assert reply(local, 'read-map')['result']['revision'] == 'r1'
        local.rpc('map.replace', 'bad-map', {'map': fixture.document, 'expected_revision': 'old'})
        assert reply(local, 'bad-map')['error']['data']['revision'] == 'r1'
        # A recoverable job ID still appears while docked but only sorties earn track points.
        fixture.state, fixture.allowed, fixture.revision = 'Docked', ['StartMowing'], 44
        time_docked = time.monotonic()
        position = json.loads(message(local, 'position/json', lambda msg: msg.timestamp > time_docked).payload)
        assert position['attributes']['job_id'] == 'test-job' and position['attributes']['session_id'] == ''
        local.rpc('position.history', 'docked-track', {'job_id': 'test-job'})
        assert reply(local, 'docked-track')['result'] == {'error': 'not found'}

        fixture.state, fixture.allowed, fixture.revision = 'Undocking', [], 45
        fixture.outing_job_id, fixture.outing_sequence = fixture.job_id, 45
        fixture.area_id = 'lawn'
        initial = json.loads(message(local, 'position/json', lambda msg: json.loads(msg.payload)[
            'attributes']['session_id'] != '').payload)
        session = initial['attributes']['session_id']
        assert session != 'test-session'
        area = json.loads(message(local, 'events/json', lambda msg: json.loads(msg.payload)['type'] == 'AREA').payload)
        assert area['area_name'] == 'Front lawn' and (area['x'], area['y']) == (2.0, 4.0)
        fixture.state, fixture.revision = 'Transit', 46
        fixture.blade_feedback_valid, fixture.blade_rpm = False, 250.0
        fixture.telemetry_online = True
        time_coasting = time.monotonic()
        message(local, 'sensors/om_mow_motor_rpm/data', lambda msg: msg.payload == b'250.0')
        position = json.loads(message(local, 'position/json', lambda msg: msg.timestamp > time_coasting).payload)
        assert position['attributes'] == {'job_id': 'test-job', 'session_id': session, 'blades': True}
        local.rpc('position.history', 'track', {'job_id': 'test-job'})
        assert reply(local, 'track')['result']['segments'][0]['points'][0] == [2.0, 4.0]

        fixture.reason_code, fixture.revision = 'RAIN_RETURN', 47
        rain = json.loads(message(local, 'events/json', lambda msg: json.loads(msg.payload).get('reason') ==
                                  'Rain detected').payload)
        assert rain['type'] == 'DOCKING' and (rain['x'], rain['y']) == (2.0, 4.0)
        fixture.battery_low = True
        spin_until(lambda: gateway.hardware.message and gateway.hardware.message.battery_low)
        fixture.reason_code, fixture.revision = 'CHARGE_OR_COOLING_RETURN', 48
        battery_return = json.loads(message(local, 'events/json', lambda msg: json.loads(msg.payload).get(
            'reason_code') == 'CHARGE_OR_COOLING_RETURN' and json.loads(msg.payload)['type'] == 'DOCKING').payload)
        assert battery_return['reason'] == 'Battery low'
        fixture.state, fixture.reason_code, fixture.revision = 'Docked', '', 49
        fixture.outing_job_id, fixture.outing_sequence = '', 0
        time_docked = time.monotonic()
        message(local, 'robot_state/json', lambda msg: msg.timestamp > time_docked and json.loads(msg.payload)[
            'current_state'] == 'IDLE')
        pump(0.5)
        parked_points = gateway.history.db.execute('SELECT COUNT(*) FROM points').fetchone()[0]
        pump(0.6)
        assert gateway.history.db.execute('SELECT COUNT(*) FROM points').fetchone()[0] == parked_points
        time_unknown = time.monotonic()
        fixture.state, fixture.revision, fixture.accuracy = 'RecoveryBackup', 50, -1.0
        fixture.outing_job_id, fixture.outing_sequence = fixture.job_id, 50
        subsequent = json.loads(message(local, 'position/json', lambda msg: json.loads(msg.payload)[
            'attributes']['session_id'] not in ('', session)).payload)
        assert subsequent['attributes']['session_id'] != session
        message(local, 'sensors/om_gps_accuracy/availability', lambda msg: msg.timestamp > time_unknown
                and msg.payload == b'offline')
        unknown = json.loads(message(local, 'robot_state/json', lambda msg: msg.timestamp > time_unknown
                                    and json.loads(msg.payload)['gps_percentage'] == 0).payload)
        assert unknown['pose']['pos_accuracy'] >= 0
        fixture.state, fixture.allowed, fixture.revision = 'Ready', ['StartNavigationTest'], 51
        fixture.outing_job_id, fixture.outing_sequence = '', 0
        spin_until(lambda: gateway.mission.message.revision == 51)
        local.rpc('mission.command', 'blade-off-test', {'command': 'StartNavigationTest', 'expected_revision': 51})
        assert reply(local, 'blade-off-test')['result']['accepted']
        assert fixture.commands[-1].command == 'StartNavigationTest'
        fixture.state, fixture.allowed, fixture.revision = 'Transit', ['Dock', 'Pause'], 52
        fixture.blade_off = True
        test_state = json.loads(message(local, 'robot_state/json', lambda msg: json.loads(msg.payload)[
            'current_state'] == 'NAVIGATION_TEST').payload)
        assert test_state['blade_off_test'] == 1 and test_state['current_area'] == 0
        snapshot = json.loads(message(local, 'mission/state/json', lambda msg: (json.loads(msg.payload)[
            'mission'] or {}).get('blade_off_test') is True).payload)
        assert snapshot['mission']['state'] == 'Transit' and snapshot['mission']['current_area'] == 0

        local.rpc('map.replace', 'save-map', [{'areas': [], 'docking_stations': []}])
        assert reply(local, 'save-map')['result'] == 'Successfully stored map (0 areas)'
        assert fixture.document['custom'] == {'preserved': True}

        spin_until(fixture.register.service_is_ready)
        result = fixture.register.call_async(RegisterMethods.Request(node_id='fixture', methods=['fixture.echo']))
        spin_until(result.done)
        assert result.result().accepted
        owner.rpc('fixture.echo', 'provider', {'test': 1})
        assert reply(owner, 'provider')['result'] == {'test': 1}
        owner.rpc('meta.rpc.ping', 'reserved')
        owner.rpc('rpc.ping', 'ping')
        assert reply(owner, 'ping')['result'] == 'pong'

        owner_broker.stop()
        spin_until(lambda: not gateway.brokers[1].connected)
        assert gateway.local.connected
        owner_broker.start()
        spin_until(lambda: gateway.brokers[1].connected, seconds=12)
        pump(0.3)
        restored = Mqtt(owner_port, 'garden/')
        try:
            assert message(restored, 'map/json').retain
            assert message(restored, 'capabilities/json').retain
            restored.rpc('rpc.ping', 'new-session')
            assert reply(restored, 'new-session')['result'] == 'pong'
        finally:
            restored.close()

        owner.rpc('sim.emergency.set', 'stop', {'active': True})
        asserted = reply(owner, 'stop')['result']
        assert asserted['emergency_active'] and asserted['emergency_latch'] and asserted['emergency_reason'] == 5
        owner.rpc('sim.emergency.set', 'release-stop', {'active': False})
        released = reply(owner, 'release-stop')['result']
        assert not released['emergency_active'] and released['emergency_latch'] and released['emergency_reason'] == 1

        pause_action = 'mower_logic:mowing/pause'
        for revision, state_name in ((53, 'Undocking'), (54, 'DockTransit')):
            fixture.state, fixture.allowed, fixture.revision = state_name, ['Pause'], revision
            spin_until(lambda: gateway.mission.message.revision == revision)
            owner.send('action', pause_action)
            spin_until(lambda: fixture.commands[-1].expected_revision == revision)
            assert fixture.commands[-1].command == 'Pause'
            pump(0.85)
        fixture.allowed, fixture.revision = [], 55
        spin_until(lambda: gateway.mission.message.revision == 55)
        owner.send('action', pause_action)
        pump(0.1)
        assert len(fixture.commands) == 6

        fixture.timer.cancel()
        lost_at = time.monotonic()
        offline = message(owner, 'robot_state/json', lambda msg: not json.loads(msg.payload)['available'] and msg.timestamp >= lost_at)
        assert json.loads(offline.payload)['current_state'] == 'UNKNOWN'
        owner.rpc('mission.command', 'stale', {'command': 'StartMowing'})
        assert reply(owner, 'stale')['error']['data']['reason_code'] == 'MISSION_UNAVAILABLE'
        assert len(fixture.commands) == 6
    finally:
        gateway.close()
        fixture.action.destroy()
        fixture.preview_action.destroy()
        fixture.destroy_node()
        gateway.destroy_node()
        executor.shutdown()
        rclpy.shutdown()
        owner.close()
        local.close()
        owner_broker.stop()
        local_broker.stop()


@pytest.mark.skipif(shutil.which('mosquitto') is None, reason='Mosquitto executable required')
def test_outing_survives_gateway_process_restart_and_rotates_after_docking(tmp_path):
    """Keep one outing across a gateway crash and start another after docking."""
    port = available_port()
    broker = Broker(tmp_path / 'restart-broker.conf', port)
    client = Mqtt(port)
    rclpy.init()
    fixture = Mower()
    executor = SingleThreadedExecutor()
    executor.add_node(fixture)
    log = (tmp_path / 'mqtt-gateway.log').open('wb')
    process = None

    def launch():
        """Start a gateway process against the persistent test database."""
        return subprocess.Popen([
            sys.executable, '-c', 'from openmower_gateway_runtime.node import main; main()',
            '--ros-args', '-p', f'mqtt_port:={port}', '-p', f'history_path:={tmp_path / "gateway.sqlite3"}',
        ], stdout=log, stderr=subprocess.STDOUT)

    def receive(topic, predicate):
        """Wait for a matching JSON payload while spinning the fixture."""
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.025)
            if process.poll() is not None:
                raise AssertionError((tmp_path / 'mqtt-gateway.log').read_text())
            while not client.messages.empty():
                msg = client.messages.get_nowait()
                if msg.topic == topic and msg.payload:
                    value = json.loads(msg.payload)
                    if predicate(value):
                        return value
        raise AssertionError(f'No matching {topic} packet')

    def track_at(x, job='test-job'):
        """Publish one job position and wait for its MQTT observation."""
        fixture.pose_x = x
        return receive('position/json', lambda value: value['x'] == x and value['attributes']['job_id'] == job)

    def crash():
        """Stop the gateway abruptly to test recovery without orderly shutdown."""
        process.kill()
        process.wait(timeout=3)

    fixture.state, fixture.revision = 'Cutting', 12
    fixture.outing_sequence, fixture.outing_job_id = 11, fixture.job_id
    try:
        process = launch()
        session = track_at(2.1)['attributes']['session_id']
        assert session
        crash()
        process = launch()
        assert track_at(2.2)['attributes']['session_id'] == session
        fixture.state, fixture.revision = 'DockTransit', 13
        fixture.job_id = ''  # The finishing job cleared its progress checkpoint.
        assert track_at(2.3)['attributes']['session_id'] == session
        crash()
        process = launch()
        assert track_at(2.4)['attributes']['session_id'] == session
        client.rpc('position.history.delete', 'protect-return', {'job_id': 'test-job'})
        assert receive('rpc/response', lambda value: value['id'] == 'protect-return')['result'] == {'deleted': 0}
        client.rpc('position.history', 'after-restart', {'job_id': 'test-job'})
        history = receive('rpc/response', lambda value: value['id'] == 'after-restart')['result']['segments']
        assert {point[0] for segment in history for point in segment['points']} >= {2.1, 2.2, 2.3, 2.4}
        assert {segment['attributes']['session_id'] for segment in history} == {session}

        # All docked observations occur while the gateway is down. The next
        # outing shares the checkpoint ID but has a different mission sequence.
        crash()
        fixture.state, fixture.revision = 'Docked', 14
        fixture.outing_sequence, fixture.outing_job_id = 0, ''
        for _ in range(8):
            executor.spin_once(timeout_sec=0.025)
        fixture.state, fixture.revision, fixture.job_id = 'Cutting', 17, 'test-job'
        fixture.outing_sequence, fixture.outing_job_id = 16, fixture.job_id
        process = launch()
        departed = track_at(2.5)['attributes']['session_id']
        assert departed and departed != session

        fixture.process_id, fixture.revision = 'replacement-mission', 17
        receive('mission/state/json', lambda value: (value['mission'] or {}).get('session_id') == fixture.process_id)
        replaced = track_at(2.6)['attributes']['session_id']
        assert replaced and replaced != departed
        fixture.state, fixture.revision = 'Docked', 18
        fixture.outing_sequence, fixture.outing_job_id = 0, ''
        receive('mission/state/json', lambda value: (value['mission'] or {}).get('state') == 'Docked')
        assert track_at(2.7)['attributes']['session_id'] == ''
        with sqlite3.connect(tmp_path / 'gateway.sqlite3') as database:
            assert database.execute('SELECT 1 FROM active_outing').fetchone() is None
    finally:
        if process is not None and process.poll() is None:
            crash()
        log.close()
        fixture.action.destroy()
        fixture.preview_action.destroy()
        fixture.destroy_node()
        executor.shutdown()
        rclpy.shutdown()
        client.close()
        broker.stop()


@pytest.mark.skipif(shutil.which('mosquitto') is None, reason='Mosquitto executable required')
def test_mqtt3_owner_is_read_only(tmp_path):
    """Verify that an MQTT 3 owner can read state but cannot change it."""
    port, owner_port = available_port(), available_port()
    local_broker, owner_broker = Broker(tmp_path / 'local-ro.conf', port), Broker(tmp_path / 'owner-ro.conf', owner_port)
    owner = Mqtt(owner_port, 'observer/')
    rclpy.init(args=['--ros-args', '-p', f'mqtt_port:={port}', '-p', f'history_path:={tmp_path / "ro.sqlite3"}',
                     '-p', 'external_mqtt_enabled:=true', '-p', 'external_mqtt_host:=127.0.0.1',
                     '-p', 'external_mqtt_read_only:=true', '-p', f'external_mqtt_port:={owner_port}',
                     '-p', 'external_mqtt_topic_prefix:=observer'])
    executor = SingleThreadedExecutor()
    gateway, fixture = Gateway(), Mower()
    executor.add_node(gateway)
    executor.add_node(fixture)

    def wait(topic, predicate=lambda _msg: True):
        """Collect the requested topic while servicing gateway callbacks."""
        until = time.monotonic() + 6
        while time.monotonic() < until:
            executor.spin_once(timeout_sec=0.025)
            while not owner.messages.empty():
                owner.backlog.append(owner.messages.get_nowait())
            for index, msg in enumerate(owner.backlog):
                if msg.topic == owner.prefix + topic and predicate(msg):
                    return owner.backlog.pop(index)
        raise AssertionError(f'No message on {topic}')

    try:
        wait('robot_state/json', lambda msg: json.loads(msg.payload)['available'])
        actions = wait('actions/json')
        assert not any(action['enabled'] for action in json.loads(actions.payload))
        owner.send('action', 'mower_logic:idle/start_mowing')
        owner.rpc('mission.command', 'blocked', {'command': 'StartMowing'})
        denied = wait('rpc/response', lambda msg: json.loads(msg.payload)['id'] == 'blocked')
        assert json.loads(denied.payload)['error']['message'] == 'Broker connection is read-only'
        owner.rpc('rpc.methods', 'methods')
        methods = json.loads(wait('rpc/response').payload)['result']
        assert 'mission.command' not in methods and 'map.get' in methods
        assert not fixture.commands
    finally:
        gateway.close()
        fixture.action.destroy()
        fixture.preview_action.destroy()
        fixture.destroy_node()
        gateway.destroy_node()
        executor.shutdown()
        rclpy.shutdown()
        owner.close()
        owner_broker.stop()
        local_broker.stop()


@pytest.mark.skipif(any(shutil.which(exe) is None for exe in ('mosquitto', 'mosquitto_passwd')),
                    reason='Mosquitto and its password tool are required')
@pytest.mark.parametrize(('profile', 'console_option'), [
    ('v2', 'owner_ui_enabled:=true'),
    ('simulation', 'simulation_enabled:=true'),
])
def test_installation_settings_and_telemetry_are_confined_to_local_owner(tmp_path, profile, console_option):
    """Check access to private settings and telemetry from local and external clients."""
    port, external_port = available_port(), available_port()
    acl = tmp_path / 'acls'
    acl.write_text('user gateway\ntopic readwrite #\nuser ordinary\ntopic readwrite rpc/#\n'
                   'topic read params/#\nuser owner\ntopic readwrite owner/rpc/#\n')
    passwords = tmp_path / 'passwords'
    for index, name in enumerate(('gateway', 'ordinary', 'owner')):
        args = ['mosquitto_passwd', '-b']
        if index == 0:
            args.append('-c')
        subprocess.run([*args, str(passwords), name, 'test-pass'], check=True, capture_output=True)
    user = 'user root\n' if os.geteuid() == 0 else ''
    local_broker = Broker(tmp_path / 'settings.conf', port,
                          f'{user}allow_anonymous false\npassword_file {passwords}\nacl_file {acl}\n')
    external_broker = Broker(tmp_path / 'external.conf', external_port)
    ordinary = Mqtt(port, credentials=('ordinary', 'test-pass'))
    owner = Mqtt(port, credentials=('owner', 'test-pass'))
    external = Mqtt(external_port, 'observer/')
    config = tmp_path / 'config.yaml'
    config.write_text(f'schema_version: 3\nhardware: {{profile: {profile}}}\ntelemetry: {{level: NONE}}\n'
                      'nodes: {mission: {outline_count: 1}}\nprivate_value: stay-local\n')
    rclpy.init(args=['--ros-args', '-p', f'mqtt_port:={port}', '-p', f'history_path:={tmp_path / "cfg.sqlite3"}',
                     '-p', 'mqtt_username:=gateway', '-p', 'mqtt_password:=test-pass',
                     '-p', 'local_owner_rpc_enabled:=true', '-p', console_option,
                     '-p', 'owner_ui_port:=0', '-p', f'config_path:={config}',
                     '-p', f'data_dir:={tmp_path}', '-p', 'external_mqtt_enabled:=true',
                     '-p', 'external_mqtt_host:=127.0.0.1', '-p', f'external_mqtt_port:={external_port}',
                     '-p', 'external_mqtt_topic_prefix:=observer'])
    executor = SingleThreadedExecutor()
    gateway = Gateway()
    fixture = Mower()
    observer = Node('status_observer')
    heartbeat = []
    observer.create_subscription(String, 'gateway/status', lambda msg: heartbeat.append(json.loads(msg.data)), LATCHED)
    executor.add_node(gateway)
    executor.add_node(observer)
    executor.add_node(fixture)

    def recv(client, topic, test=lambda _value: True):
        """Decode the next matching reply from the selected client."""
        until = time.monotonic() + 5
        while time.monotonic() < until:
            executor.spin_once(timeout_sec=0.025)
            while not client.messages.empty():
                client.backlog.append(client.messages.get_nowait())
            for index, message in enumerate(client.backlog):
                if message.topic != client.prefix + topic:
                    continue
                value = json.loads(message.payload)
                if test(value):
                    client.backlog.pop(index)
                    return value
        raise AssertionError(f'No {topic} response')

    def request(client, method, tag, params=None, private=False, retained=False):
        """Send a tagged RPC and read its response from the corresponding channel."""
        client.rpc(method, tag, params, retain=retained, private=private)
        return recv(client, 'owner/rpc/response' if private else 'rpc/response',
                    lambda value: value.get('id') == tag)

    from concurrent.futures import ThreadPoolExecutor
    import urllib.error
    import urllib.request

    http = ThreadPoolExecutor(max_workers=1)

    def browser(endpoint, body, *, cookie=None, origin=None):
        """Keep ROS callbacks running while the HTTP request is in flight."""
        def send():
            """Send the owner request with the specified browser origin and session."""
            headers = {'Content-Type': 'application/json',
                       'Origin': origin or gateway.owner_ui.origin}
            if cookie:
                headers['Cookie'] = cookie
            url = gateway.owner_ui.origin + '/owner/api/' + endpoint
            req = urllib.request.Request(url, json.dumps(body).encode(), headers)
            try:
                response = urllib.request.urlopen(req, timeout=9)
            except urllib.error.HTTPError as error:
                response = error
            with response:
                return response.code, json.load(response), response.headers.get('Set-Cookie')

        work = http.submit(send)
        deadline = time.monotonic() + 10
        while not work.done() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.025)
        return work.result(timeout=0)

    try:
        assert gateway.owner_ui.server_address[0] == '127.0.0.1'
        index = urllib.request.urlopen(gateway.owner_ui.origin).read().decode()
        assert 'Mower settings' in index and 'Project telemetry' in index
        assert browser('rpc', {'method': 'telemetry.get'}, origin='http://other.invalid')[0] == 403
        assert browser('rpc', {'method': 'telemetry.get'})[0] == 401
        assert browser('login', {'username': 'owner', 'password': 'wrong'})[0] == 401
        code, result, cookie = browser('login', {'username': 'owner', 'password': 'test-pass'})
        assert code == 200 and result['signed_in']
        assert 'HttpOnly' in cookie and 'SameSite=Strict' in cookie and 'Secure' in cookie
        cookie = cookie.split(';', 1)[0]
        code, result, _ = browser('rpc', {'method': 'telemetry.get'}, cookie=cookie)
        assert code == 200 and result['result']['level'] == 'NONE'
        assert browser('logout', {}, cookie=cookie)[0] == 200
        assert browser('rpc', {'method': 'telemetry.get'}, cookie=cookie)[0] == 401

        info = recv(ordinary, 'params/info/json')
        assert info['values']['outline_count'] == 1
        assert 'revision' not in info and 'stay-local' not in json.dumps(info)
        assert not request(external, 'rpc.methods', 'remote-methods')['result'].count('telemetry.get')
        assert request(external, 'telemetry.get', 'remote-telemetry')['error']['code'] == -32601
        assert request(ordinary, 'telemetry.preview', 'public-preview', {'level': 'FULL'})['error']['code'] == -32601
        ordinary.rpc('telemetry.preview', 'acl-denied', {'level': 'FULL'}, private=True)
        methods = request(owner, 'rpc.methods', 'admin-methods', private=True)['result']
        assert 'telemetry.preview' in methods and 'params.save' in methods
        assert not any(b'acl-denied' in m.payload for m in owner.backlog if m.topic.endswith('rpc/response'))
        assert request(owner, 'telemetry.preview', 'retained-confirmation',
                       {'level': 'FULL'}, private=True, retained=True)['error']['code'] == -32003

        old = request(owner, 'params.get', 'get', private=True)['result']
        edits = {'params': {'outline_count': 2}}
        assert request(ordinary, 'params.set', 'public-write', edits)['error']['code'] == -32601
        assert request(owner, 'params.set', 'owner-apply', edits, private=True)['result'] == edits['params']
        assert 'outline_count: 1' in config.read_text()
        assert request(owner, 'params.preview', 'cfg-preview', edits, private=True)['result']['requires_restart'] is False
        assert request(owner, 'params.save', 'bad', {
            'expected_revision': old['revision'], 'params': {'enable_mower': True},
        }, private=True)['error']['code'] == -32602
        saved = request(owner, 'params.save', 'save', {**edits, 'expected_revision': old['revision']}, private=True)
        assert saved['result']['saved'] and saved['result']['requires_restart'] is False
        assert 'outline_count: 2' in config.read_text() and 'private_value: stay-local' in config.read_text()
        assert request(owner, 'params.save', 'conflict', {**edits, 'expected_revision': old['revision']},
                       private=True)['error']['data']['reason_code'] == 'SETTINGS_REVISION_CONFLICT'

        preview = request(owner, 'telemetry.preview', 'preview', {'level': 'FULL'}, private=True)['result']
        assert preview['preview_level'] == 'FULL' and preview['confirmation'] and preview['outbound_level'] == 'NONE'
        assert request(owner, 'telemetry.preview', 'preview',
                       {'level': 'FULL'}, private=True)['error']['code'] == -32003
        done = request(owner, 'telemetry.set', 'confirm', {
            'level': 'FULL', 'confirmation': preview['confirmation'],
        }, private=True)['result']
        assert done['level'] == 'FULL' and done['outbound_level'] == 'NONE'
        assert request(owner, 'telemetry.set', 'opt-out', {'level': 'NONE'}, private=True)['result']['level'] == 'NONE'
        until = time.monotonic() + 3
        while time.monotonic() < until and len(heartbeat) < 3:
            executor.spin_once(timeout_sec=0.025)
        assert heartbeat[-1]['schema'] == 1
        assert heartbeat[-1]['stamp_unix'] > heartbeat[-2]['stamp_unix']
        assert heartbeat[-1]['local_connected']
    finally:
        http.shutdown(wait=True)
        gateway.close()
        gateway.destroy_node()
        fixture.action.destroy()
        fixture.preview_action.destroy()
        fixture.destroy_node()
        observer.destroy_node()
        executor.shutdown()
        rclpy.shutdown()
        for client in (ordinary, owner, external):
            client.close()
        local_broker.stop()
        external_broker.stop()
