"""Live settings through Mosquitto, the installed mission node, and a real ROS action goal."""

import json
import os
import queue
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest
import rclpy
import yaml
from ament_index_python.packages import get_package_prefix
from openmower_interfaces.action import PlanCoverage
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor

from openmower_gateway_runtime.node import Gateway
from test_mosquitto import Broker, Mqtt, available_port

sys.path.append(str(Path(__file__).resolve().parents[2] / 'openmower_mission' / 'test'))
from mission_ros_test import Fixture, stop, until


class PlanningFixture(Fixture):
    """Keep a real planning request pending while the test tries to edit settings."""

    def __init__(self):
        """Prepare an idle mower and a barrier for pending coverage requests."""
        super().__init__()
        self.emergency_active = False
        self.emergency_latched = False
        self.navigation_active = True
        self.preview = []
        self.plans = []
        self.release = threading.Event()

    def coverage(self, goal):
        """Complete previews immediately and hold job plans until the test releases them."""
        request = goal.request
        if request.preview_only:
            self.preview.append(request)
            goal.succeed()
            return PlanCoverage.Result(success=True, plan_id='preview:settings')
        self.plans.append(request)
        self.release.wait(timeout=10)
        if goal.is_cancel_requested:
            goal.canceled()
            return PlanCoverage.Result()
        return super().coverage(goal)


@pytest.mark.skipif(any(shutil.which(exe) is None for exe in ('mosquitto', 'mosquitto_passwd')),
                    reason='Mosquitto and its password tool are required')
def test_live_apply_rollback_restart_and_no_mid_job_tuning(tmp_path):
    """Verify temporary edits, saved settings and rejection of changes during a job."""
    port = available_port()
    acl = tmp_path / 'acl'
    acl.write_text('user gateway\ntopic readwrite #\nuser owner\ntopic readwrite #\n')
    passwords = tmp_path / 'pass'
    for index, name in enumerate(('gateway', 'owner')):
        args = ['mosquitto_passwd', '-b', *(['-c'] if index == 0 else [])]
        subprocess.run([*args, str(passwords), name, 'test-pass'], check=True, capture_output=True)
    user = 'user root\n' if os.geteuid() == 0 else ''
    broker = Broker(tmp_path / 'broker.conf', port,
                    f'{user}allow_anonymous false\npassword_file {passwords}\nacl_file {acl}\n')
    owner = Mqtt(port, credentials=('owner', 'test-pass'))
    config = tmp_path / 'settings.yaml'
    config.write_text('schema_version: 3\nhardware: {profile: v2}\ntelemetry: {level: NONE}\n'
                      'nodes: {mission: {outline_count: 1, outline_overlap_count: 0}}\n')
    rclpy.init(args=['--ros-args', '-p', f'mqtt_port:={port}', '-p', f'history_path:={tmp_path / "cfg.sqlite3"}',
                     '-p', 'mqtt_username:=gateway', '-p', 'mqtt_password:=test-pass',
                     '-p', 'local_owner_rpc_enabled:=true', '-p', 'owner_ui_port:=0',
                     '-p', f'config_path:={config}', '-p', f'data_dir:={tmp_path}'])
    fixture = PlanningFixture()
    executor = MultiThreadedExecutor(num_threads=5)
    executor.add_node(fixture)
    worker = threading.Thread(target=executor.spin)
    worker.start()
    gateway_ready = queue.Queue()
    gateway_stop = threading.Event()

    def spin_gateway():
        """Run the gateway on its own executor and close it on the owning thread."""
        gateway = Gateway()
        runner = SingleThreadedExecutor()
        runner.add_node(gateway)
        gateway_ready.put(gateway)
        while not gateway_stop.is_set():
            runner.spin_once(timeout_sec=0.025)
        gateway.close()
        gateway.destroy_node()
        runner.shutdown()

    gateway_worker = threading.Thread(target=spin_gateway)
    gateway_worker.start()
    gateway = gateway_ready.get(timeout=5)
    plant = threading.Thread(target=fixture.run_plant)
    plant.start()

    base = Path(get_package_prefix('openmower_mission'))
    executable = base / 'lib/openmower_mission/mission_node'
    chart = base / 'share/openmower_mission/graph/mission_v1.xml'

    def launch():
        """Start the mission node with the current saved outline settings."""
        saved = yaml.safe_load(config.read_text())['nodes']['mission']
        return subprocess.Popen([
            str(executable), '--ros-args', '-p', f'checkpoint_path:={tmp_path / "job.checkpoint"}',
            '-p', f'chart_path:={chart}', '-p', 'publish_yasmin_viewer:=false',
            '-p', 'enable_mower:=true', '-p', 'dock_settle_seconds:=0.20',
            '-p', f'outline_count:={saved["outline_count"]}',
            '-p', f'outline_overlap_count:={saved["outline_overlap_count"]}',
        ])

    sequence = 0

    def request(method, params=None, private=False):
        """Match an RPC reply to its request on the chosen MQTT channel."""
        nonlocal sequence
        sequence += 1
        identifier = f'tuning-{sequence}'
        owner.rpc(method, identifier, params, private=private)
        expected = 'owner/rpc/response' if private else 'rpc/response'
        deadline = time.monotonic() + 6
        while time.monotonic() < deadline:
            if owner.messages.empty():
                time.sleep(.025)
                continue
            msg = owner.messages.get_nowait()
            if msg.topic != expected:
                continue
            value = json.loads(msg.payload)
            if value['id'] == identifier:
                return value
        raise AssertionError(f'No response for {method}')

    def action(action_id, allowed):
        """Wait for the required mission command before sending the owner action."""
        until(lambda: ((current := gateway.mission.message) is not None
                       and current.revision == fixture.state.revision and allowed in current.allowed_commands),
              f'Home Assistant action {allowed} ready')
        owner.send('action', 'mower_logic:' + action_id)

    count = 'outline_count'
    overlap = 'outline_overlap_count'
    mission = launch()
    try:
        fixture.await_state(lambda value: value.state == 'Docked' and 'StartMowing' in value.allowed_commands,
                            'initial idle mission')
        until(lambda: gateway.map_document and gateway.owner.live, 'live setting values')
        initial = request('params.get', private=True)['result']
        assert initial['values'][count] == initial['effective_values'][count] == 1
        assert gateway.owner_ui is None

        action('idle/start_area_recording', 'StartRecording')
        fixture.await_state(lambda value: value.state == 'Recording' and not value.recording_collecting,
                            'recording opened with point collection paused')
        action('area_recording/start_recording', 'BeginPolygon')
        fixture.await_state(lambda value: value.recording_collecting, 'polygon starts')
        action('area_recording/auto_point_collecting_disable', 'DisableAutomaticCollection')
        fixture.await_state(lambda value: not value.recording_automatic, 'manual point collection selected')
        initial_points = len(gateway.recording_overlay)
        for index, (x, y) in enumerate(((0.1, 0.1), (0.8, 0.1), (0.8, 0.8)), start=initial_points + 1):
            fixture.x, fixture.y = x, y
            until(lambda: ((pose := gateway.pose.message) is not None and pose.pose.pose.position.x == x
                           and pose.pose.pose.position.y == y), 'recording pose published')
            if index > initial_points + 1:
                time.sleep(0.26)
            action('area_recording/collect_point', 'SampleRecording')
            until(lambda: len(gateway.recording_overlay) == index,
                  f'collected polygon point {index}')
        action('area_recording/auto_point_collecting_enable', 'EnableAutomaticCollection')
        fixture.await_state(lambda value: value.recording_automatic, 'automatic point collection selected')
        action('area_recording/stop_recording', 'FinishPolygon')
        fixture.await_state(lambda value: value.state == 'Recording' and not value.recording_collecting,
                            'polygon collection stopped without leaving recording')
        action('area_recording/finish_discard', 'DiscardRecordingDraft')
        fixture.await_state(lambda value: value.reason_code == 'RECORDING_DRAFT_DISCARDED', 'draft discarded')
        fixture.x, fixture.y = fixture.dock, 0.0
        action('area_recording/exit_recording_mode', 'DiscardRecording')
        fixture.await_state(lambda value: value.state in ('Ready', 'Docked'), 'recording exited')

        tuning = 'add_fake_obstacle'
        boot = 'docking_waiting_time'
        assert request('params.set', {'params': {tuning: True}}, private=True)['result'][tuning] is True
        stored = request('params.get', private=True)['result']
        assert stored['fields'][tuning]['type'] == 'boolean' and stored['effective_values'][tuning] is True
        assert stored['fields'][boot]['apply_mode'] == 'restart'
        assert request('params.set', {'params': {boot: 1.5}}, private=True)['error']['code'] == -32602


        edits = {count: 3, overlap: 2}
        assert request('params.set', {'params': edits}, private=True)['result'] == edits
        stored = request('params.get', private=True)['result']
        assert stored['effective_values'][count] == 3 and stored['values'][count] == 1
        assert request('mowing.plan', {'area_id': 'lawn'})['result']['preview_only']
        assert fixture.preview[-1].outline_count == 3 and fixture.preview[-1].outline_overlap_count == 2

        bad = {count: 1, 'outline_offset': 0.3}
        assert request('params.set', {'params': bad}, private=True)['error']['data']['reason_code'] == 'LIVE_SETTINGS_REJECTED'
        atomic = request('params.get', private=True)['result']
        assert atomic['effective_values'][count] == 3
        assert atomic['effective_values']['outline_offset'] == 0.0

        rolled_back = request('params.rollback', {'expected_revision': initial['revision']}, private=True)['result']
        assert rolled_back['effective_values'][count] == 1
        assert request('params.set', {'params': {count: 4}}, private=True)['result'][count] == 4
        prior_session = fixture.state.session_id
        stop(mission)
        mission = launch()
        fixture.await_state(lambda value: value.session_id != prior_session and value.state == 'Docked'
                            and 'StartMowing' in value.allowed_commands, 'idle mission after restart')
        until(lambda: gateway.owner.live and gateway.owner.live[count] == 1, 'saved value after restart')

        assert request('params.set', {'params': edits}, private=True)['result'] == edits
        save = request('params.save', {'expected_revision': initial['revision'], 'params': edits},
                       private=True)['result']
        assert save['saved'] and not save['requires_restart']
        assert yaml.safe_load(config.read_text())['nodes']['mission']['outline_count'] == 3
        prior_session = fixture.state.session_id
        stop(mission)
        mission = launch()
        fixture.await_state(lambda value: value.session_id != prior_session and value.state == 'Docked'
                            and 'StartMowing' in value.allowed_commands, 'saved motion settings after restart')
        assert fixture.send('StartMowing', 'tuned-job').accepted
        plan = until(lambda: fixture.plans and fixture.plans[-1], 'actual mowing plan request')
        assert not plan.preview_only and plan.outline_count == 3 and plan.outline_overlap_count == 2
        assert fixture.state.outing_sequence > 0 and fixture.state.outing_job_id == fixture.state.job_id
        assert request('params.set', {'params': {count: 4}}, private=True)['error']['data']['reason_code'] == 'LIVE_SETTINGS_REJECTED'
    finally:
        fixture.release.set()
        if mission.poll() is None:
            stop(mission)
        fixture.finish_plant.set()
        plant.join(timeout=3)
        executor.shutdown()
        worker.join(timeout=3)
        gateway_stop.set()
        gateway_worker.join(timeout=3)
        fixture.destroy_node()
        rclpy.shutdown()
        owner.close()
        broker.stop()
