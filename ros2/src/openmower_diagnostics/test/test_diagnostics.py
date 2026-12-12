import copy
import errno
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import time

import pytest
import yaml

from openmower_diagnostics.catalog import FAULTS
from openmower_diagnostics.cli import main
from openmower_diagnostics.full import LOG_CODES, decode_report, make_report
from openmower_diagnostics.health import NAVIGATION_OBSERVATIONS, assess, navigation_observation, safe_code, support_view
from openmower_diagnostics.local import json_bytes
from openmower_diagnostics.low_policy import FAULT_CODES
from openmower_diagnostics.privacy import Privacy
from openmower_diagnostics.receiver import RETENTION_SECONDS, Vault
from openmower_diagnostics.run import RunCapture
from openmower_diagnostics.sender import Outbox

#: Synthetic private marker that must never appear in a shared report.
SECRET = 'SYNTHETIC_53.1234_Place_serial_key_job'


@pytest.fixture
def installation(tmp_path):
    """Create separate configuration and data paths for one test mower."""
    config = tmp_path / 'mower_params.yaml'
    config.write_text('schema_version: 3\nhardware: {profile: v1}\nfirmware:\n  secret: ' + SECRET + '\n')
    data = tmp_path / 'data'
    data.mkdir()
    return config, data


@pytest.fixture
def mower_map():
    """Create a georeferenced test yard with identifiable private fields."""
    origin_x, origin_y = 456789.0, 5432100.0

    def point(dx, dy):
        """Offset a vertex from the test origin and attach altitude."""
        return {'x': origin_x + dx, 'y': origin_y + dy, 'altitude': 11843.2, 'label': SECRET}

    return {'areas': [{'id': SECRET, 'properties': {'type': 'mow', 'name': SECRET},
                       'outline': [point(0, 0), point(10, 0), point(10, 5), point(0, 5)],
                       'holes': [[point(4, 1), point(5, 1), point(4, 2)]]}],
            'docking_stations': [{'id': SECRET, 'position': point(1, 0), 'heading': 0}],
            'datum': [53.1234, 12.3456]}


@pytest.fixture
def report(mower_map):
    """Produce a full report from synthetic map, plan and motion data."""
    start = 1731223903.1343
    return make_report(
        mower_map, [{'kind': 'cut', 'points': [[456791, 5432103], [456797, 5432103]], 'id': SECRET}],
        [{'point': [456791, 5432103], 'heading': 0, 'velocity': [1, 0], 'at': start, 'host': SECRET},
         {'point': [456797, 5432103], 'heading': 0, 'velocity': [1, 0], 'at': start + 6}],
        [{'type': 'state', 'state': 'Cutting', 'at': start, 'log': SECRET},
         {'type': 'fault', 'code': 'HARDWARE_STATUS_STALE', 'at': start + 3, 'log': SECRET},
         {'type': 'fault', 'code': SECRET, 'at': start + 4},
         {'type': 'blade', 'state': 'measured_moving', 'at': start + 5}],
        start,
    )


def test_native_fault_with_ros_and_broker_down(installation, monkeypatch, capsys):
    """Check local fault reporting and support export without ROS or MQTT."""
    config, data = installation
    (data / 'run').mkdir()
    import time
    health = {'schema': 1, 'source': 'openmower-v1-bridge', 'observed_unix_sec': int(time.time()),
              'code': 'V1_MAINBOARD_STALE', 'board_ready': 0, 'board_frames_rejected': 9,
              'board_errno': errno.ENOENT, 'raw': SECRET}
    (data / 'run/v1-health.jsonl').write_bytes(json_bytes(health))
    monkeypatch.setattr(subprocess, 'run', lambda *args, **kwargs: (_ for _ in ()).throw(FileNotFoundError()))
    arguments = ['--config', str(config), '--data-dir', str(data)]
    assert main(arguments + ['doctor']) == 0
    doctor = capsys.readouterr().out
    assert 'V1_MAINBOARD_STALE' in doctor
    assert 'SERIAL_FRAMES_CORRUPT' in doctor
    assert 'SERIAL_PORT_MISSING' in doctor
    assert 'Motor stop is unconfirmed' in doctor
    assert 'check mainboard power and the serial cable' in doctor
    assert 'Mainboard ready appears after fresh feedback returns' in doctor
    assert SECRET not in doctor
    assert main(arguments + ['support']) == 0
    assert SECRET not in capsys.readouterr().out
    assert main(arguments + ['support', '--output', str(data / 'support.json')]) == 0
    assert (data / 'support.json').stat().st_mode & 0o777 == 0o600
    assert 'last_seen' not in (data / 'support.json').read_text()
    assert main(arguments + ['support', '--output', str(data / 'support.json')]) == 2


def test_prerequisite_faults_and_recovery(installation, mower_map, monkeypatch):
    """Distinguish missing prerequisites from stale observations after recovery."""
    cfg, data = installation
    (data / 'map.json').write_bytes(json_bytes(mower_map))
    monkeypatch.setattr('openmower_diagnostics.health._remaining_storage', lambda _: True)
    observations = {
        'hardware': {'at': 501, 'online': True, 'code': 'XBOT_PEER_UNAVAILABLE', 'dock_contact': True, 'charging': False},
        'localization': {'at': 501, 'position_valid': True, 'heading_valid': False, 'code': 'HEADING_UNCONFIRMED'},
        'mission': {'at': 501, 'state': 'Paused', 'rejections': ['BLADE_CONFIRMATION_UNAVAILABLE'],
                    'code': 'RECORDING_SAVE_FAILED'},
        'ntrip': {'at': 501, 'code': 'RTCM_TIMEOUT', 'rtcm_recent': False},
        'gateway': {'at': 501, 'local_connected': False},
    }
    one = assess(cfg, data, observations=observations, now=502)
    assert 'XBOT_PEER_UNAVAILABLE' in [item['code'] for item in one['faults']]
    assert set(['XBOT_PEER_UNAVAILABLE', 'DOCK_CHARGING_UNCONFIRMED', 'HEADING_UNCONFIRMED', 'BLADE_CONFIRMATION_UNAVAILABLE',
                'RECORDING_SAVE_FAILED', 'NTRIP_CORRECTIONS_UNAVAILABLE', 'STORAGE_EXHAUSTED', 'BROKER_UNAVAILABLE']
               ).issubset({entry['code'] for entry in one['faults']})
    saved = next(event for event in one['faults'] if event['code'] == 'RECORDING_SAVE_FAILED')
    assert saved['observed']['saved_revision'] == one['map_revision']
    assert one['map_revision'] not in json.dumps(support_view(one))
    observations['hardware'].update(at=503, emergency_latched=True)
    next_status = assess(cfg, data, observations=observations, previous=one, now=504)
    assert next_status['first_failure'] == 'HARDWARE_EMERGENCY'
    assert next(event['first_seen'] for event in next_status['faults'] if event['code'] == 'XBOT_PEER_UNAVAILABLE') == 501
    observations['hardware'].update(at=505, online=True, emergency_latched=False, code='')
    recovered = assess(cfg, data, observations=observations, previous=next_status, now=506)
    assert 'HARDWARE_EMERGENCY' not in {event['code'] for event in recovered['faults']}
    stale = assess(cfg, data, observations=observations, now=510)
    codes = {event['code'] for event in stale['faults']}
    assert 'GATEWAY_STATUS_STALE' in codes and 'BROKER_UNAVAILABLE' not in codes


def test_catalog_is_actionable():
    """Require a diagnosis and a corrective action for each known fault."""
    for key, entry in FAULTS.items():
        assert key.isupper()
        assert entry.severity in {'waiting', 'operator', 'emergency'}
        assert all((entry.capability, entry.message, entry.check, entry.recovery))


@pytest.mark.parametrize('code', [
    'HARDWARE_BLADE_DIRECTION_WAIT', 'HARDWARE_MOTOR_TEMPERATURE_UNKNOWN', 'NAVIGATION_NOT_READY', 'JOB_AREA_UNAVAILABLE',
    'ACTION_OWNER_MISMATCH', 'ACTION_RESULT_UNAVAILABLE', 'MISSION_CHART_FAILED',
    'PASSIVE_STATE_GUARD_REJECTED', 'PASSIVE_STATE_ACTIVE',
    'MANUAL_INPUT_REQUIRED', 'MANUAL_INPUT_EXPIRED', 'MANUAL_INPUT_INVALID', 'MANUAL_MOWING_INTERLOCK',
    'MANUAL_MOWING_DOCKED', 'MANUAL_MOWING_ACTIVE', 'MANUAL_MOWING_INACTIVE',
    'MAP_EDIT_NOT_ALLOWED', 'STOP_BEFORE_EDITING_MAP', 'MAP_CLEAR_FAILED',
    'MANUAL_MOWING_HOLD', 'ALIGNMENT_BLADE_NOT_STOPPED', 'RECOVERY_MOTION_FAILED',
    'RECORDING_POLYGON_TOO_SHORT', 'GPS_TIMEOUT', 'BLADE_REST_UNCONFIRMED',
    'BLADE_DIRECTION_WAIT_TIMEOUT', 'HARDWARE_BLADE_TIMING_UNVERIFIED', 'HARDWARE_BLADE_DUTY_ZERO',
    'HEADING_MOTION_STALE', 'HEADING_MOTION_UNAVAILABLE', 'HEADING_MOTION_DISAGREEMENT', 'HEADING_CONFIDENCE_EXHAUSTED',
])
def test_reported_faults_have_local_help_without_widening_telemetry(code):
    """Keep operator guidance independent of the outbound code allowlist."""
    assert safe_code(code) == code
    assert FAULTS[code] != FAULTS['COMPONENT_ERROR']
    assert code not in LOG_CODES and code not in FAULT_CODES


def test_normal_mission_transitions_and_unknown_code(installation, mower_map):
    """Exclude normal state changes and private fault text from support data."""
    config, data = installation
    config.write_text('schema_version: 3\nhardware: {profile: simulation}\n')
    (data / 'map.json').write_bytes(json_bytes(mower_map))
    observations = {
        'hardware': {'at': 501, 'online': True},
        'mission': {'at': 501, 'state': 'Recording'},
    }
    mission = observations['mission']
    for code in ('DOCK_RECORDING_SAVED', 'IDLE_EXTENSION_STARTED', 'MANUAL_INPUT_RELEASED', 'MANUAL_MOWING_AUTHORIZED',
                 'MANUAL_MOWING_STOPPED', 'MAP_CLEARED', 'PASSIVE_STATE_OUTCOME', 'RECORDING_COLLECTION_STARTED',
                 'RECORDING_COLLECTION_STOPPED', 'REDOCK_AUTHORIZED', 'SKIP_REQUESTED',
                 'RECORDING_AUTOMATIC_ENABLED', 'RECORDING_DRAFT_DISCARDED', 'RECOVERY_FORWARD_ATTEMPT'):
        mission['code'] = code
        status = assess(config, data, observations=observations, now=502)
        assert status['observations']['mission']['code'] == code
        assert status['faults'] == []
    mission.update(code=SECRET, rejections=[SECRET])
    status = assess(config, data, observations=observations, now=502)
    assert [item['code'] for item in status['faults']] == ['COMPONENT_ERROR']
    assert SECRET not in json.dumps(status)
    assert SECRET not in json.dumps(support_view(status))


@pytest.mark.parametrize(('navigation_ready', 'start_allowed', 'rejections', 'first_failure'), [
    (True, False, ['MOWER_DISABLED'], 'MOWER_DISABLED'),
    (True, False, ['NO_DOCK'], 'NO_DOCK'),
    (False, False, ['NAVIGATION_NOT_READY'], 'NAVIGATION_NOT_READY'),
    (False, False, ['DRIVE_NOT_READY'], 'NAVIGATION_NOT_READY'),
    (None, False, ['MOWER_DISABLED'], 'NAVIGATION_NOT_READY'),
    (None, True, [], None),
])
def test_navigation_diagnosis_rechecks_retained_pause_reason(
        installation, mower_map, navigation_ready, start_allowed, rejections, first_failure):
    """Recheck Nav2 before treating a saved pause reason as a current fault."""
    config, data = installation
    config.write_text('schema_version: 3\nhardware: {profile: simulation}\n')
    (data / 'map.json').write_bytes(json_bytes(mower_map))
    mission = {'at': 501, 'state': 'Paused', 'code': 'NAVIGATION_NOT_READY',
               'start_allowed': start_allowed, 'rejections': rejections}
    if navigation_ready is not None:
        mission['navigation_ready'] = navigation_ready
    observations = {'hardware': {'at': 501, 'online': True}, 'mission': mission}
    status = assess(config, data, observations=observations, now=502)
    assert status['ready_to_start'] == start_allowed
    assert status['first_failure'] == first_failure
    assert status['observations']['mission']['code'] == 'NAVIGATION_NOT_READY'

    # Old and current on-disk diagnostic JSON use the same schema.
    snapshot = data / 'run/diagnostics.json'
    snapshot.parent.mkdir()
    snapshot.write_bytes(json_bytes(status))
    assert assess(config, data, now=503)['first_failure'] == first_failure
    stale = assess(config, data, now=510)
    assert not stale['ready_to_start']
    assert 'NAVIGATION_NOT_READY' not in {fault['code'] for fault in stale['faults']}


@pytest.mark.parametrize('token', NAVIGATION_OBSERVATIONS)
def test_navigation_observation_discards_service_name(token):
    """Extract only known readiness observations from service diagnostics."""
    detail = f'Nav2 reports a readiness observation (/{SECRET}/is_active). [nav2:{token}]'
    assert navigation_observation(detail) == token
    assert navigation_observation(f'{detail} trailing text') is None
    assert navigation_observation(f'Unknown [nav2:{SECRET}]') is None


@pytest.mark.parametrize('observation', ['request_timeout', None, SECRET, True, [SECRET], {'service': SECRET}])
@pytest.mark.parametrize(('state', 'code', 'rejections'), [
    ('Docked', 'DOCK_CONTACT', ['NAVIGATION_NOT_READY']),
    ('Paused', 'NAVIGATION_NOT_READY', []),
])
def test_navigation_observation_is_allowlisted_on_doctor_reread(
        installation, mower_map, observation, state, code, rejections):
    """Validate the saved observation again when the operator reads it."""
    config, data = installation
    config.write_text('schema_version: 3\nhardware: {profile: simulation}\n')
    (data / 'map.json').write_bytes(json_bytes(mower_map))
    observations = {'hardware': {'at': 501, 'online': True},
                    'mission': {'at': 501, 'state': state, 'code': code, 'navigation_ready': False,
                                'rejections': rejections, 'navigation_observation': observation, 'detail': SECRET}}
    snapshot = data / 'run/diagnostics.json'
    snapshot.parent.mkdir()
    snapshot.write_bytes(json_bytes({'schema': 1, 'observations': observations}))
    status = assess(config, data, now=502)
    assert status['first_failure'] == 'NAVIGATION_NOT_READY'
    fault = status['faults'][0]
    expected = 'request_timeout' if observation == 'request_timeout' else None
    assert fault['observed'].get('navigation_observation') == expected
    assert ('request timed out' in fault['check']) == (expected is not None)
    assert SECRET not in json.dumps(status)
    assert SECRET not in json.dumps(support_view(status))
    assert 'NAVIGATION_NOT_READY' not in {fault['code'] for fault in assess(config, data, now=510)['faults']}


def test_report_geo_free_geometry_and_receiver_rejection(report):
    """Preserve relative geometry and reject identifying fields at the receiver."""
    encoded = json_bytes(report)
    for private in (SECRET.encode(), b'53.1234', b'456789', b'5432100', b'1731223903', b'11843.2'):
        assert private not in encoded
    assert [point['elapsed_s'] for point in report['trace']] == [0, 6]
    assert len(report['events']) == 3
    first, second = report['trace']
    a, b = first['point'], second['point']
    assert math.dist(a, b) == pytest.approx(6, abs=0.002)
    assert first['heading'] == pytest.approx(math.atan2(b[1] - a[1], b[0] - a[0]), abs=0.001)
    assert first['velocity'] == pytest.approx([math.cos(first['heading']), math.sin(first['heading'])], abs=0.001)
    assert report['plan'][0]['points'] == [a, b]
    assert len(report['map']['areas'][0]['holes']) == 1
    assert report['map']['docks'][0]['heading'] == first['heading']
    assert decode_report(encoded) == report
    changed = copy.deepcopy(report)
    changed['trace'][0]['serial'] = 'leaked'
    with pytest.raises(ValueError):
        decode_report(json_bytes(changed))
    changed = copy.deepcopy(report)
    changed['events'][0]['state'] = SECRET
    with pytest.raises(ValueError):
        decode_report(json_bytes(changed))
    with pytest.raises(ValueError):
        decode_report(encoded.replace(b'"schema":1', b'"schema":1,"schema":1'))


def test_run_uses_fresh_job_map_and_actual_plan(tmp_path, mower_map):
    """Build reports from the active job map and the plan the mower accepted."""
    path = tmp_path / 'map.json'
    path.write_bytes(json_bytes(mower_map))
    canonical = json.dumps(mower_map, ensure_ascii=False, allow_nan=False, sort_keys=True, separators=(',', ':'))
    revision = hashlib.sha256(canonical.encode()).hexdigest()
    now = [0]
    run = RunCapture(path, clock=lambda: now[0])
    plan = {'plan_id': SECRET, 'job_id': SECRET, 'map_revision': revision,
            'segments': [{'kind': 'cut', 'points': [[456791, 5432103], [456797, 5432103]]}]}
    run.mission('old-job', 'Cutting', False)
    run.plan(json.dumps(plan))
    assert run.job is None
    run.mission('', 'Ready', False)
    run.mission(SECRET, 'Planning', False)
    run.plan(json.dumps({**plan, 'map_revision': 'stale'}))
    assert not run.plans
    run.plan(json.dumps(plan))
    run.pose(456791, 5432103, 0, [1, 0])
    now[0] = 3
    run.blade(True, 2800.0)
    run.mission(SECRET, 'Cutting', False)
    run.faults(['HEADING_MOTION_STALE'])
    run.pose(456797, 5432103, 0, [1, 0])
    now[0] = 4
    run.faults(['HEADING_CONFIDENCE_EXHAUSTED'])
    outgoing = run.mission('', 'Ready', False)
    assert outgoing is not None
    assert len(outgoing['plan']) == 1
    assert outgoing['events'][1]['state'] == 'measured_moving'
    assert [event for event in outgoing['events'] if event['type'] == 'fault'] == [
        {'type': 'fault', 'code': 'HEADING_UNCONFIRMED', 'elapsed_s': 3},
    ]
    assert SECRET not in json.dumps(outgoing)


def _qualify(monkeypatch):
    """Supply a test deployment for consent and transport checks."""
    monkeypatch.setattr('openmower_diagnostics.privacy.deployment',
                        lambda: {'revision': 'ab' * 32, 'receiver': 'https://receiver.example/report',
                                 'relay': 'https://relay.example/deliver'})


def test_none_invalid_and_low_create_no_outbound_state(installation, monkeypatch):
    """Prevent unapproved configurations from leaving outbound state on disk."""
    config, data = installation
    monkeypatch.setattr('openmower_diagnostics.privacy.deployment',
                        lambda: pytest.fail('NONE/LOW read the project deployment'))
    p = Privacy(config, data)
    assert p.describe()['outbound_level'] == 'NONE'
    assert p.reconcile() is None
    assert not p.queue.exists()
    config.write_text('schema_version: 3\ntelemetry: {level: UNKNOWN}')
    assert p.describe()['level'] == 'NONE'
    preview = p.preview('LOW')
    assert 'Withheld' in preview['availability']
    level = p.set_level('LOW', preview['confirmation'])
    assert level['level'] == 'LOW' and level['outbound_level'] == 'NONE'
    assert not p.queue.exists()
    assert not p.consent.exists()


def test_preview_downgrade_and_restore(installation, mower_map, report, monkeypatch):
    """Check preview confirmation, consent changes and restoration after restart."""
    config, data = installation
    (data / 'map.json').write_bytes(json_bytes(mower_map))
    _qualify(monkeypatch)
    p = Privacy(config, data)
    assert p.preview('FULL')['report']['map']['areas']
    with pytest.raises(ValueError):
        p.set_level('FULL', 'wrong')
    status = p.set_level('FULL', p.preview('FULL')['confirmation'])
    assert status['outbound_level'] == 'FULL'
    epoch = p.grant()[0]
    assert p.prepare(epoch, report)
    assert p.preview('FULL')['report'] == report
    updated = config.with_suffix('.tmp')
    updated.write_bytes(config.read_bytes() + b'new_settings: true\n')
    os.replace(updated, config)
    assert p.grant()[0] == epoch
    restore_data = data / 'restore'
    restore_data.mkdir()
    assert Privacy(config, restore_data).grant()[0] is None
    assert p.set_level('LOW')['outbound_level'] == 'NONE'
    assert not p.queue.exists()
    restarted = Privacy(config, data)
    assert not restarted.prepare(epoch, report)
    assert restarted.reconcile() is None
    assert restarted.set_level('NONE')['level'] == 'NONE'


def test_retry_limit_persists_across_restart_and_optout(installation, report, monkeypatch):
    """Keep the send budget across process restarts and consent changes."""
    config, data = installation
    _qualify(monkeypatch)
    p = Privacy(config, data)
    p.set_level('FULL', p.preview('FULL')['confirmation'])
    epoch = p.grant()[0]
    assert p.prepare(epoch, report)
    calls = []

    def fail(data, revision):
        """Record each report and consent revision before simulating a connection failure."""
        calls.append((decode_report(data)['report_id'], revision))
        raise ConnectionError('unreachable')

    for _ in range(4):
        outbox = Outbox(p, epoch, exchange=fail)
        outbox.attempt()
        outbox.close()
    assert calls == [(report['report_id'], 'ab' * 32)] * 3
    assert not p.reports(epoch)
    assert p.prepare(epoch, report)
    outbox = Outbox(p, epoch, exchange=fail)
    p.set_level('NONE')
    outbox.attempt()
    outbox.close()
    assert len(calls) == 3


def test_receiver_retention_and_deduplication(report, tmp_path):
    """Check that duplicate reports share one record and expired reports disappear."""
    import time
    vault = Vault(tmp_path)
    raw = json_bytes(report)
    assert vault.accept(raw) == 202
    path = tmp_path / (report['report_id'] + '.json')
    before = path.stat().st_mtime
    assert vault.accept(raw) == 202
    assert path.stat().st_mtime == before
    assert len(list(tmp_path.glob('*.json'))) == 1
    expired = time.time() - RETENTION_SECONDS - 1
    os.utime(path, (expired, expired))
    vault.expire()
    assert not path.exists()


def test_v2_sound_health_is_local_and_profile_scoped(tmp_path):
    """Keep sound faults local to installations that use V2 audio."""
    config = tmp_path / "mower.yaml"
    data = tmp_path / "data"
    run = data / "run"
    run.mkdir(parents=True)
    enabled = {
        "hardware": {"profile": "v2"},
        "firmware": {"services": {"sound": {"enabled": True}}},
    }
    config.write_text(yaml.safe_dump(enabled))
    now = time.time()
    sound = run / "sound-health.json"
    assert "SOUND_STATUS_STALE" in {fault["code"] for fault in assess(config, data, now=now)["faults"]}
    sound.write_bytes(json_bytes({
        "schema": 1, "source": "sound_sync", "at": now, "code": "SOUND_VOLUME_UNCONFIRMED", "missing": 2,
    }))
    status = assess(config, data, now=now)
    faults = {fault["code"]: fault for fault in status["faults"] if fault["source"] == "sound_sync"}
    assert set(faults) == {"SOUND_VOLUME_UNCONFIRMED", "SOUND_CLIPS_UNAVAILABLE"}
    assert faults["SOUND_CLIPS_UNAVAILABLE"]["observed"] == {"missing_clips": 2}
    assert status["first_failure"] != "SOUND_CLIPS_UNAVAILABLE"
    for profile in ("v1", "simulation"):
        enabled["hardware"]["profile"] = profile
        config.write_text(yaml.safe_dump(enabled))
        assert not any(fault["source"] == "sound_sync" for fault in assess(config, data, now=now)["faults"])
