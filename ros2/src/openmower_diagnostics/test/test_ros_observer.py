"""Exercise the installed typed ROS observer with a synthetic mower."""

import json
import signal
import subprocess
import sys
import time

import pytest

#: ROS client library required for the live observer tests.
rclpy = pytest.importorskip('rclpy')
pytest.importorskip('openmower_interfaces')
from openmower_interfaces.msg import HardwareStatus, LocalizationStatus, MissionState
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String

from openmower_diagnostics.node import Diagnostics


def test_typed_topics_drive_operator_status(tmp_path, monkeypatch):
    """Check that operator status reflects messages from the ROS graph."""
    cfg = tmp_path / 'mower_params.yaml'
    cfg.write_text('schema_version: 3\nhardware: {profile: simulation}\ntelemetry: {level: NONE}\n')
    monkeypatch.setattr('openmower_diagnostics.node.Outbox', lambda *_: pytest.fail('NONE started a FULL worker'))
    monkeypatch.setattr('openmower_diagnostics.node.LowOutbox', lambda *_: pytest.fail('NONE started a LOW worker'))
    rclpy.init(args=['--ros-args', '-p', f'data_dir:={tmp_path}', '-p', f'config_path:={cfg}'])
    node = Diagnostics()
    fixture = rclpy.create_node('diagnostics_fixture')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(fixture)
    try:
        hardware = fixture.create_publisher(HardwareStatus, 'hardware/status', node.latched)
        mission = fixture.create_publisher(MissionState, 'mission/state', node.latched)
        localization = fixture.create_publisher(LocalizationStatus, 'localization/status', 5)
        gateway = fixture.create_publisher(String, 'gateway/status', node.latched)
        statuses = []
        fixture.create_subscription(String, 'diagnostics/operator',
                                    lambda status: statuses.append(json.loads(status.data)), node.latched)
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            hardware.publish(HardwareStatus(online=True, emergency_known=True, emergency_latched=True, dock_contact=True))
            mission.publish(MissionState(state='Emergency', reason_code='HARDWARE_EMERGENCY',
                                         command_rejections=['StartMowing=EMERGENCY_ACKNOWLEDGEMENT_REQUIRED']))
            localization.publish(LocalizationStatus(position_valid=True, heading_valid=False,
                                                   fault_code='HEADING_UNCONFIRMED'))
            gateway.publish(String(data='{"schema_version":1,"local_connected":false,"owner_connected":false}'))
            for _ in range(8):
                executor.spin_once(timeout_sec=0.1)
            if statuses and statuses[-1]['state'] == 'Emergency':
                break
        assert statuses[-1]['first_failure'] == 'HARDWARE_EMERGENCY'
        assert statuses[-1]['motor_stop'] == 'unconfirmed'
        assert {'HEADING_UNCONFIRMED', 'BROKER_UNAVAILABLE', 'EMERGENCY_ACKNOWLEDGEMENT_REQUIRED'}.issubset(
            {event['code'] for event in statuses[-1]['faults']})
        for observed, expected in (('UNRECOGNIZED_SENSOR_REASON', 'COMPONENT_ERROR'),
                                   ('POSITION_UNAVAILABLE', 'POSITION_UNAVAILABLE')):
            localization.publish(LocalizationStatus(fault_code=observed))
            deadline = time.monotonic() + 4
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.1)
                if statuses[-1]['observations']['localization']['code'] == expected:
                    break
            assert statuses[-1]['observations']['localization']['code'] == expected
        assert (tmp_path / 'run/diagnostics.json').exists()
        assert not (tmp_path / 'run/telemetry-pending').exists()
    finally:
        executor.shutdown()
        node.destroy_node()
        fixture.destroy_node()
        rclpy.try_shutdown()


def test_repeated_shutdown_signal_allows_cleanup(tmp_path):
    """Allow the observer to finish cleanup when a second interrupt arrives."""
    cfg = tmp_path / 'mower_params.yaml'
    cfg.write_text('schema_version: 3\nhardware: {profile: simulation}\ntelemetry: {level: NONE}\n')
    # Hold the node in cleanup so the second SIGINT always arrives during shutdown.
    child = '''
from pathlib import Path
import sys
import time

from openmower_diagnostics.node import Diagnostics, main

data = Path(sys.argv.pop(1))
destroy_node = Diagnostics.destroy_node

def wait_during_cleanup(self):
    (data / 'closing').touch()
    while not (data / 'finish').exists():
        time.sleep(0.01)
    return destroy_node(self)

Diagnostics.destroy_node = wait_during_cleanup
main()
'''
    command = [sys.executable, '-c', child, str(tmp_path), '--ros-args', '-p', f'data_dir:={tmp_path}',
               '-p', f'config_path:={cfg}', '-p', 'use_sim_time:=true']
    with subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True) as process:
        try:
            for marker in (tmp_path / 'run/diagnostics.json', tmp_path / 'closing'):
                deadline = time.monotonic() + 8
                while not marker.exists() and process.poll() is None and time.monotonic() < deadline:
                    time.sleep(0.01)
                assert marker.exists(), f'Diagnostics did not reach {marker.name}'
                process.send_signal(signal.SIGINT)
            (tmp_path / 'finish').touch()
            output, _ = process.communicate(timeout=5)
            assert process.returncode == 0, output
        finally:
            if process.poll() is None:
                process.kill()
