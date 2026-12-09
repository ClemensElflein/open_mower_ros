import json
import queue
import shutil
import socket
import subprocess
import time

import paho.mqtt.client as mqtt
import pytest
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TwistStamped
from openmower_gateway.msg import RpcRequest, RpcResponse
from openmower_gateway.srv import RegisterMethods
from openmower_interfaces.action import PlanCoverage
from openmower_interfaces.msg import CoverageSegment, HardwareStatus, LocalizationStatus, MissionState
from openmower_interfaces.srv import GetMap, MissionCommand, SaveMap
from rclpy.action import ActionServer
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState
from std_srvs.srv import SetBool

from openmower_gateway_runtime.node import Gateway, LATCHED
from openmower_gateway_runtime.wire import bson


def available_port():
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        return sock.getsockname()[1]


class Broker:
    def __init__(self, path, port):
        self.path = path
        self.port = port
        self.path.write_text(f'listener {port} 127.0.0.1\nallow_anonymous true\n')
        self.process = None
        self.start()

    def start(self):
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
        if self.process is not None:
            self.process.terminate()
            self.process.wait(timeout=4)
            self.process = None


class Mqtt:
    def __init__(self, port, prefix=''):
        self.prefix = prefix
        self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, protocol=mqtt.MQTTv311)
        self.messages = queue.Queue()
        self.backlog = []
        self.client.on_connect = lambda client, *args: client.subscribe(prefix + '#', qos=1)
        self.client.on_message = lambda _client, _userdata, msg: self.messages.put(msg)
        self.client.connect('127.0.0.1', port)
        self.client.loop_start()

    def send(self, topic, payload, retain=False):
        result = self.client.publish(self.prefix + topic, payload, qos=1, retain=retain)
        result.wait_for_publish(timeout=1)
        assert result.is_published()

    def rpc(self, method, request_id, params=None, retain=False):
        request = {'jsonrpc': '2.0', 'id': request_id, 'method': method}
        if params is not None:
            request['params'] = params
        self.send('rpc/request', json.dumps(request), retain=retain)

    def close(self):
        self.client.disconnect()
        self.client.loop_stop()


class Mower(Node):
    def __init__(self):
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
        ])
        self.preview_goals = []
        self.sim_requests = []
        self.action = ActionServer(self, PlanCoverage, 'coverage/plan', self.plan)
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
        self.sim_requests.append(request.data)
        response.success = True
        return response

    def plan(self, handle):
        self.preview_goals.append(handle.request)
        segment = CoverageSegment()
        for x, y in ((1.0, 1.0), (1.5, 1.0), (2.0, 1.0), (2.0, 2.0)):
            pose = PoseStamped()
            pose.pose.position.x, pose.pose.position.y = x, y
            segment.path.poses.append(pose)
        handle.succeed()
        return PlanCoverage.Result(success=True, plan_id='preview:test', segments=[segment])

    def tick(self):
        stamp = self.get_clock().now().to_msg()
        msg = MissionState(state=self.state, revision=self.revision, allowed_commands=self.allowed,
                           command_rejections=['AcknowledgeEmergency=EMERGENCY_CAUSE_NOT_CLEAR'],
                           job_id='test-job', session_id='test-session')
        msg.header.stamp = stamp
        self.pub.publish(msg)
        hw = HardwareStatus(online=True, emergency_known=True, drive_ready=True, rain=True,
                            charging=True, dock_contact=True, blade_feedback_valid=True, blade_rpm=100.0)
        hw.header.stamp = stamp
        self.hw.publish(hw)
        loc = LocalizationStatus(position_valid=True, heading_valid=True)
        loc.header.stamp = stamp
        self.loc.publish(loc)
        pose = PoseWithCovarianceStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = 'map'
        pose.pose.pose.position.x = 2.0
        pose.pose.pose.position.y = 4.0
        pose.pose.pose.orientation.w = 1.0
        self.pose.publish(pose)
        battery = BatteryState(percentage=0.75, voltage=26.0)
        battery.header.stamp = stamp
        self.battery.publish(battery)

    def command(self, req, res):
        self.commands.append(req)
        res.accepted = req.check_revision and req.expected_revision == self.revision
        res.revision = self.revision
        res.reason_code = 'OK'
        return res

    def get_map(self, _req, res):
        res.success, res.revision, res.map_json = True, self.saved_revision, json.dumps(self.document)
        return res

    def save_map(self, req, res):
        if req.expected_revision == self.saved_revision:
            self.saved_revision = 'r2'
            self.document = json.loads(req.map_json)
            res.success = True
        else:
            res.reason = 'map changed'
        res.revision = self.saved_revision
        return res

    def provider(self, msg):
        self.rpc.publish(RpcResponse(node_id=msg.node_id, call_id=msg.call_id, result=msg.params))


@pytest.mark.skipif(shutil.which('mosquitto') is None, reason='Mosquitto executable required')
def test_leaf_brokers_retain_legacy_contract_and_guard_ros_commands(tmp_path):
    port, owner_port = available_port(), available_port()
    local_broker, owner_broker = Broker(tmp_path / 'local.conf', port), Broker(tmp_path / 'owner.conf', owner_port)
    local, owner = Mqtt(port), Mqtt(owner_port, 'garden/')
    # Existing broker contents should never drive a new gateway session.
    owner.send('action', 'mower_logic:idle/start_mowing', retain=True)
    rclpy.init(args=['--ros-args', '-p', f'mqtt_port:={port}', '-p', f'history_path:={tmp_path / "test.sqlite3"}',
                     '-p', 'external_mqtt_enabled:=true', '-p', 'external_mqtt_host:=127.0.0.1',
                     '-p', f'external_mqtt_port:={owner_port}', '-p', 'external_mqtt_topic_prefix:=garden',
                     '-p', 'datum_set:=true', '-p', 'datum_lat:=48.0', '-p', 'datum_long:=11.0',
                     '-p', 'simulation_enabled:=true'])
    executor = SingleThreadedExecutor()
    gateway, fixture = Gateway(), Mower()
    executor.add_node(gateway)
    executor.add_node(fixture)

    def spin_until(condition, seconds=5):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.025)
            if result := condition():
                return result
        raise AssertionError('condition not reached')

    def pump(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.025)

    def message(client, topic, predicate=lambda _msg: True):
        def receive():
            while not client.messages.empty():
                client.backlog.append(client.messages.get_nowait())
            for index, msg in enumerate(client.backlog):
                if msg.topic == client.prefix + topic and predicate(msg):
                    return client.backlog.pop(index)
            return None
        return spin_until(receive)

    def reply(client, request_id):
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
        assert not started.retain
        assert not fixture.commands
        def has_start(msg):
            return any(row['action_id'] == 'mower_logic:idle/start_mowing' and row['enabled']
                       for row in json.loads(msg.payload))

        message(owner, 'actions/json', has_start)
        message(owner, 'map/json', lambda msg: bool(msg.payload))
        late = Mqtt(owner_port, 'garden/')
        try:
            assert message(late, 'actions/json', has_start).retain
            latest = message(late, 'mission/state/json')
            assert latest.retain and json.loads(latest.payload)['mission']['revision'] == 42
            assert message(late, 'map/json').retain
            version = message(late, 'version')
            assert version.retain and json.loads(version.payload)['version'] == 'ros2'
        finally:
            late.close()
        assert message(local, 'version').payload == bson({'version': 'ros2'})
        assert float(message(owner, 'sensors/om_v_battery/data').payload) == 26.0
        assert message(local, 'sensors/om_mow_motor_rpm/bson').payload == bson({'d': 100.0})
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

        fixture.state, fixture.allowed, fixture.revision = 'Recording', [], 43
        message(owner, 'robot_state/json', lambda msg: json.loads(msg.payload)['current_state'] == 'AREA_RECORDING')
        owner.send('teleop', bson({'vx': 0.5, 'vz': -0.75}), retain=True)
        pump(0.15)
        assert not fixture.moves
        owner.send('teleop', bson({'vx': 0.5, 'vz': -0.75}))
        owner.send('teleop', bson({'vx': 0.5, 'vz': -0.75}))
        pump(0.1)
        assert not fixture.moves
        owner.send('teleop', bson({'vx': 0.0, 'vz': 0.0}))
        spin_until(lambda: fixture.moves)
        assert fixture.moves[-1].twist.linear.x == 0
        owner.send('teleop', bson({'vx': 0.5, 'vz': -0.75}))
        spin_until(lambda: fixture.moves[-1].twist.linear.x == 0.5)
        assert fixture.moves[-1].twist.angular.z == -0.75
        assert fixture.moves[-1].header.frame_id == 'base_link'
        spin_until(lambda: fixture.moves[-1].twist.linear.x == 0, seconds=0.8)
        moves_after_stop = len(fixture.moves)
        for _ in range(3):
            owner.send('teleop', bson({'vx': 0.5, 'vz': -0.75}))
        pump(0.2)
        assert len(fixture.moves) == moves_after_stop

        local.rpc('mowing.plan', 'preview', {'area_id': 'lawn'})
        plan = reply(local, 'preview')['result']
        assert plan['plan_id'] == 'preview:test'
        assert plan['paths'][0]['pose_index'] == [0, 2, 3]
        assert fixture.preview_goals[-1].preview_only and fixture.preview_goals[-1].map_revision == 'r1'
        assert fixture.preview_goals[-1].clearance_radius == 0.38
        owner.rpc('sim.movement.set', 'movement', {'allowed': False})
        assert reply(owner, 'movement')['result']['movement_allowed'] is False
        assert fixture.sim_requests == [True]

        local.rpc('map.get', 'read-map')
        assert reply(local, 'read-map')['result']['revision'] == 'r1'
        local.rpc('map.replace', 'bad-map', {'map': fixture.document, 'expected_revision': 'old'})
        assert reply(local, 'bad-map')['error']['data']['revision'] == 'r1'
        local.rpc('map.replace', 'save-map', [{'areas': [], 'docking_stations': []}])
        assert reply(local, 'save-map')['result'] == 'Successfully stored map (0 areas)'
        assert fixture.document['custom'] == {'preserved': True}
        local.rpc('position.history', 'track', {'job_id': 'test-job'})
        assert reply(local, 'track')['result']['segments'][0]['points'][0] == [2.0, 4.0]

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

        fixture.timer.cancel()
        lost_at = time.monotonic()
        offline = message(owner, 'robot_state/json', lambda msg: not json.loads(msg.payload)['available'] and msg.timestamp >= lost_at)
        assert json.loads(offline.payload)['current_state'] == 'UNKNOWN'
        owner.rpc('mission.command', 'stale', {'command': 'StartMowing'})
        assert reply(owner, 'stale')['error']['data']['reason_code'] == 'MISSION_UNAVAILABLE'
        assert len(fixture.commands) == 3
    finally:
        gateway.close()
        fixture.action.destroy()
        fixture.destroy_node()
        gateway.destroy_node()
        executor.shutdown()
        rclpy.shutdown()
        owner.close()
        local.close()
        owner_broker.stop()
        local_broker.stop()


@pytest.mark.skipif(shutil.which('mosquitto') is None, reason='Mosquitto executable required')
def test_mqtt3_owner_is_read_only(tmp_path):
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
        fixture.destroy_node()
        gateway.destroy_node()
        executor.shutdown()
        rclpy.shutdown()
        owner.close()
        owner_broker.stop()
        local_broker.stop()
