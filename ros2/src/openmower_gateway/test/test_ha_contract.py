"""Opt-in acceptance test against a disposable Home Assistant instance."""

import json
import os
import secrets
import threading
import time
import urllib.parse
import urllib.request

import pytest
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from openmower_interfaces.msg import HardwareStatus, LocalizationStatus, MissionState
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import BatteryState

from openmower_gateway_runtime.node import Gateway
from test_mosquitto import Broker, Mower


def wait(condition, description, timeout=30):
    """Retry a startup check until it returns a value or the deadline expires."""
    deadline = time.monotonic() + timeout
    last = None
    while time.monotonic() < deadline:
        try:
            if value := condition():
                return value
        except (OSError, ValueError) as error:
            last = str(error)
        time.sleep(0.25)
    raise AssertionError(f'{description}: {last}')


class HomeAssistant:
    """Drive a disposable Home Assistant instance through its HTTP and WebSocket APIs."""

    def __init__(self, base_url):
        """Set the address of the disposable Home Assistant instance."""
        self.base = base_url.rstrip('/')
        self.token = None

    def request(self, path, body=None, raw=None):
        """Send an API request and decode its JSON response."""
        headers = {'Authorization': f'Bearer {self.token}'} if self.token else {}
        if body is not None:
            raw = json.dumps(body).encode()
            headers['Content-Type'] = 'application/json'
        req = urllib.request.Request(self.base + path, raw, headers)
        with urllib.request.urlopen(req, timeout=8) as response:
            return json.load(response)

    def onboard(self):
        """Complete first-run setup and obtain the test user's access token."""
        steps = wait(lambda: self.request('/api/onboarding'), 'test instance onboarding')
        assert any(step['step'] == 'user' and not step['done'] for step in steps), (
            'Use a fresh disposable Home Assistant config directory'
        )
        user = self.request('/api/onboarding/users', {
            'client_id': self.base + '/', 'name': 'OpenMower contract fixture', 'language': 'en',
            'username': 'mower-fixture', 'password': secrets.token_urlsafe(24),
        })
        encoded = urllib.parse.urlencode({'grant_type': 'authorization_code', 'code': user['auth_code'],
                                          'client_id': self.base + '/'}).encode()
        self.token = self.request('/auth/token', raw=encoded)['access_token']

    def flow(self, name, fields):
        """Require the integration setup flow to create a configuration entry."""
        flow = self.request('/api/config/config_entries/flow', {'handler': name, 'show_advanced_options': False})
        result = self.request('/api/config/config_entries/flow/' + flow['flow_id'], fields)
        assert result['type'] == 'create_entry', result.get('errors')

    def service(self, name, fields):
        """Call a Home Assistant service with the supplied fields."""
        return self.request('/api/services/' + name, fields)

    def state(self, name):
        """Read the current value and attributes of one entity."""
        return self.request('/api/states/' + name)

    def websocket(self, connector):
        """Open an authenticated connection for registry and restart operations."""
        url = urllib.parse.urlsplit(self.base)
        scheme = 'wss' if url.scheme == 'https' else 'ws'
        websocket = connector(f'{scheme}://{url.netloc}/api/websocket', proxy=None)
        assert json.loads(websocket.recv(timeout=5))['type'] == 'auth_required'
        websocket.send(json.dumps({'type': 'auth', 'access_token': self.token}))
        assert json.loads(websocket.recv(timeout=5))['type'] == 'auth_ok'
        return websocket

    def registry(self, connector):
        """Read the entity registry over the Home Assistant WebSocket API."""
        with self.websocket(connector) as websocket:
            websocket.send(json.dumps({'id': 1, 'type': 'config/entity_registry/list'}))
            result = json.loads(websocket.recv(timeout=8))
            return {entry['entity_id']: (entry['unique_id'], entry['config_entry_id'])
                    for entry in result['result'] if entry['platform'] == 'openmower'}

    def restart(self, client):
        """Request a restart and wait for the connection to close."""
        from websockets.exceptions import ConnectionClosed

        with self.websocket(client.connect) as websocket:
            self.service('homeassistant/restart', {})
            with pytest.raises(ConnectionClosed):
                while True:
                    websocket.recv(timeout=20)


class TransitionMower(Mower):
    """Expose mission changes to Home Assistant and record accepted commands."""

    def __init__(self, accepted):
        """Connect the mower fixture to the accepted-command log."""
        super().__init__()
        self.state = 'Docked'
        self.allowed = ['StartMowing']
        self.accepted = accepted

    def command(self, req, res):
        """Record successful mission requests for the automation checks."""
        res = super().command(req, res)
        if res.accepted:
            self.accepted.append(req.command)
            if req.command in ('StartMowing', 'Resume'):
                self.state, self.allowed = 'Cutting', ['Pause', 'Dock', 'SkipArea']
            elif req.command == 'Pause':
                self.state, self.allowed = 'Paused', ['Resume', 'Dock', 'SkipArea']
            elif req.command == 'Dock':
                self.state, self.allowed = 'Docked', ['StartMowing']
            self.revision += 1
            res.revision = self.revision
        return res

    def tick(self):
        """Publish the mower and battery values used by the Home Assistant entities."""
        stamp = self.get_clock().now().to_msg()
        msg = MissionState(state=self.state, revision=self.revision, allowed_commands=self.allowed,
                           job_id='ha-fixture-job', session_id='ha-fixture-session')
        msg.header.stamp = stamp
        self.pub.publish(msg)
        docked = self.state == 'Docked'
        hw = HardwareStatus(online=True, emergency_known=True, drive_ready=True, rain=True,
                            charging=docked, dock_contact=docked, blade_feedback_valid=True)
        hw.header.stamp = stamp
        self.hw.publish(hw)
        self.publish_telemetry(stamp)
        loc = LocalizationStatus(position_valid=True, heading_valid=True, position_accuracy=0.024)
        loc.header.stamp = stamp
        self.loc.publish(loc)
        pose = PoseWithCovarianceStamped()
        pose.header.stamp, pose.header.frame_id = stamp, 'map'
        pose.pose.pose.position.x, pose.pose.pose.position.y = 2.0, 4.0
        pose.pose.pose.orientation.w = 1.0
        self.pose.publish(pose)
        battery = BatteryState(percentage=0.75, voltage=26.0, current=0.5)
        battery.header.stamp = stamp
        self.battery.publish(battery)


def ros_mower(port, prefix, database, accepted, stop):
    """Run the gateway and mower fixture until the test requests shutdown."""
    from rclpy.signals import SignalHandlerOptions

    rclpy.init(args=['--ros-args', '-p', f'mqtt_port:={port}', '-p', 'mqtt_prefix:=mower-local',
                     '-p', 'external_mqtt_enabled:=true', '-p', 'external_mqtt_host:=127.0.0.1',
                     '-p', f'external_mqtt_port:={port}', '-p', f'external_mqtt_topic_prefix:={prefix}',
                     '-p', 'version:=fixture-ros2', '-p', f'history_path:={database}'],
               signal_handler_options=SignalHandlerOptions.NO)
    executor = SingleThreadedExecutor()
    gateway, fixture = Gateway(), TransitionMower(accepted)
    executor.add_node(gateway)
    executor.add_node(fixture)
    try:
        while not stop.is_set():
            executor.spin_once(timeout_sec=0.05)
    finally:
        gateway.close()
        fixture.preview_action.destroy()
        fixture.action.destroy()
        fixture.destroy_node()
        gateway.destroy_node()
        executor.shutdown()
        rclpy.shutdown()


@pytest.mark.skipif(os.environ.get('OPENMOWER_HA_CONTRACT') != '1',
                    reason='requires a disposable isolated Home Assistant with HACS OpenMower v0.6.3')
def test_home_assistant_registry_automation_and_mower_state_survive_restart(tmp_path):
    """Check entity identity, automation and state after a Home Assistant restart."""
    client = pytest.importorskip('websockets.sync.client')
    port = int(os.environ.get('OPENMOWER_HA_MQTT_PORT', '11883'))
    api = HomeAssistant(os.environ.get('OPENMOWER_HA_URL', 'http://127.0.0.1:8123'))
    prefix = 'wireyard'
    broker = Broker(tmp_path / 'ha-mqtt.conf', port)
    stop = threading.Event()
    accepted = []
    mower_thread = threading.Thread(target=ros_mower,
                                    args=(port, prefix, tmp_path / 'history.sqlite3', accepted, stop),
                                    daemon=True)
    try:
        mower_thread.start()
        api.onboard()
        api.flow('mqtt', {'broker': '127.0.0.1', 'port': port, 'protocol': '3.1.1',
                          'other_settings': {'set_client_cert': False, 'set_ca_cert': 'off'}})
        api.flow('openmower', {'prefix': prefix, 'latitude': 48.0, 'longitude': 11.0})
        registry = wait(lambda: api.registry(client.connect), 'mower entity registry')
        mower = next(name for name in registry if name.startswith('lawn_mower.'))
        wait(lambda: api.state(mower)['state'] == 'docked', 'docked state')
        api.request('/api/config/automation/config/wireyard_persisted', {
            'alias': 'Persisted Mower Start',
            'triggers': [{'trigger': 'state', 'entity_id': 'input_boolean.run_openmower', 'to': 'on'}],
            'conditions': [],
            'actions': [{'action': 'lawn_mower.start_mowing', 'target': {'entity_id': mower}}],
        })
        api.restart(client)
        wait(lambda: api.state(mower)['state'] == 'docked', 'docked state after Home Assistant restart')
        assert api.registry(client.connect) == registry
        for entity, state in {
            'sensor.wireyard_version': 'fixture-ros2', 'sensor.wireyard_battery': '75',
            'sensor.wireyard_gps_percentage': '88',
            'binary_sensor.wireyard_is_raining': 'on', 'binary_sensor.wireyard_emergency': 'off',
            'binary_sensor.wireyard_is_charging': 'on',
        }.items():
            wait(lambda: api.state(entity)['state'] == state, entity)
        expected = {
            'charge_voltage': 31.5, 'battery_voltage': 26.0, 'charge_current': 0.5, 'gps_accuracy': 0.024,
            'left_esc_temperature': 41.0, 'right_esc_temperature': 42.0, 'mow_esc_temperature': 45.0,
            'mow_motor_temperature': 50.0, 'mow_motor_current': 1.5,
        }
        for name, value in expected.items():
            entity = f'sensor.wireyard_{name}'
            wait(lambda: float(api.state(entity)['state']) == pytest.approx(value), entity)
        coordinates = api.state('device_tracker.wireyard_position')['attributes']
        assert coordinates['latitude'] == pytest.approx(48.000036, abs=1e-5)
        assert coordinates['longitude'] == pytest.approx(11.000027, abs=1e-5)
        api.service('input_boolean/turn_off', {'entity_id': 'input_boolean.run_openmower'})
        api.service('input_boolean/turn_on', {'entity_id': 'input_boolean.run_openmower'})
        wait(lambda: api.state(mower)['state'] == 'mowing', 'saved start automation')
        skip = 'button.wireyard_skip_area'
        wait(lambda: api.state(skip)['state'] != 'unavailable', 'skip availability')
        api.service('button/press', {'entity_id': skip})
        wait(lambda: 'SkipArea' in accepted, 'typed skip')
        # Give the fixture's next state publication the newer command revision.
        time.sleep(0.25)
        api.service('lawn_mower/pause', {'entity_id': mower})
        wait(lambda: api.state(mower)['state'] == 'paused', 'typed pause')
        api.service('lawn_mower/start_mowing', {'entity_id': mower})
        wait(lambda: api.state(mower)['state'] == 'mowing', 'typed resume')
        api.service('lawn_mower/dock', {'entity_id': mower})
        wait(lambda: api.state(mower)['state'] == 'docked', 'typed return and charging')
        assert accepted == ['StartMowing', 'SkipArea', 'Pause', 'Resume', 'Dock']
    finally:
        stop.set()
        if mower_thread.ident is not None:
            mower_thread.join(timeout=3)
        broker.stop()
