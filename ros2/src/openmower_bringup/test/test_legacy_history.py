import json

import pytest
from openmower_bringup.backup import backup, restore
from openmower_bringup.configuration import ConfigError
from openmower_bringup.legacy_history import import_history
from openmower_gateway_runtime.history import History


def journal(root, name, lines):
    path = root / name
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(''.join(json.dumps(line) + '\n' for line in lines))
    return path


def test_ros1_journals_are_imported_once_and_survive_backup(tmp_path):
    data = tmp_path / 'old-data'
    attrs = {'job_id': 'trimmed_job', 'session_id': 'first', 'blades': True}
    segment = {'attributes': attrs, 'started_at': 1780000001.25, 'points': [[1.0, 2.0], [3.0, 4.0]]}
    next_segment = {'attributes': {**attrs, 'blades': False}, 'started_at': 1780000001.75, 'points': [[3.0, 4.0]]}
    log = {'id': 'eventId', 'type': 'STATE', 't': 1780000001.15, 'state': 'MOWING', 'job_id': 'trimmed_job'}
    source = journal(data, 'position_history/1780000000_trimmed_job.jsonl', [
        {'type': 'new_segment', **segment, 'points': [[1.0, 2.0]]},
        {'type': 'append_points', 'points': [[3.0, 4.0]]},
        {'type': 'new_segment', **next_segment},
    ])
    journal(data, 'event_history/20260528.jsonl', [log])
    original = source.read_bytes()
    assert import_history(data) == {'events': 1, 'points': 3}
    assert import_history(data) == {'events': 0, 'points': 0}
    assert source.read_bytes() == original
    config = tmp_path / 'config'
    config.mkdir()
    archive, restored = tmp_path / 'backup.zip', tmp_path / 'restored'
    backup(config, data, archive)
    restore(archive, restored)
    history = History(restored / 'data/gateway.sqlite3')
    try:
        assert history.jobs() == [{'job_id': 'trimmed_job', 'timestamp': 1780000000}]
        assert history.track('trimmed_job') == {'segments': [segment, next_segment], 'buffer': []}
        assert history.dates() == ['20260528']
        assert history.events('20260528') == [log]
        assert history.delete_track(None, 'trimmed_job') == {'deleted': 0}
        assert history.delete_track(None, '') == {'deleted': 1}
        assert history.delete_events(None) == {'deleted': 1}
    finally:
        history.close()
    assert import_history(restored / 'data') == {'events': 0, 'points': 0}
    history = History(restored / 'data/gateway.sqlite3')
    try:
        assert history.jobs() == [] and history.dates() == []
    finally:
        history.close()


def test_malformed_history_reverts_all_new_records(tmp_path):
    journal(tmp_path, 'event_history/20260528.jsonl', [{'id': 'event', 'type': 'STATE', 't': 1780000001}])
    malformed = journal(tmp_path, 'position_history/1780000000_job.jsonl', [
        {'type': 'append_points', 'points': [[1.0, 2.0]]},
    ])
    with pytest.raises(ConfigError, match='Invalid track record'):
        import_history(tmp_path)
    history = History(tmp_path / 'gateway.sqlite3')
    try:
        assert not history.jobs() and not history.dates()
    finally:
        history.close()
    malformed.unlink()
    assert import_history(tmp_path) == {'events': 1, 'points': 0}


def test_older_journals_keep_mixed_job_attributes_and_stable_fallback_ids(tmp_path):
    messages = [
        {'id': 'started', 't': 1780000001.125, 'type': 'STATE', 'state': 'MOWING'},
        {'id': 'after-midnight', 't': 1780086401.125, 'type': 'BLADES', 'enabled': False},
    ]
    events = journal(tmp_path, 'events.jsonl', messages)
    positions = journal(tmp_path, 'positions.jsonl', [
        {'start_time': 1780000000.125, 'mow_enabled': True, 'points': [[1.1, 2.2]]},
        {'type': 'new_segment', 'blades': False, 'points': [[2.3, 5.2]]},
        {'type': 'append_points', 'points': [[4.5, 6.7]]},
        {'type': 'new_segment', 'attributes': {'blades': True}, 'started_at': 1780000002.125,
         'points': [[4.5, 6.7], [5.6, 7.8]]},
        {'type': 'new_segment', 'attributes': {'job_id': 'job-A', 'session_id': 'ride-one', 'blades': True},
         'started_at': 1780086401.125, 'points': [[1.0, 3.0]]},
        {'type': 'new_segment', 'attributes': {'job_id': 'job-B', 'session_id': 'ride-two', 'blades': False},
         'started_at': 1780086500.125, 'points': [[2.0, 4.0]]},
    ])
    originals = [path.read_bytes() for path in (events, positions)]
    assert import_history(tmp_path) == {'events': 2, 'points': 7}
    assert import_history(tmp_path) == {'events': 0, 'points': 0}
    history = History(tmp_path / 'gateway.sqlite3')
    try:
        dates = history.dates()
        assert len(dates) == 2 and history.events(dates[-1]) + history.events(dates[0]) == messages
        job_b, job_a, fallback = [entry['job_id'] for entry in history.jobs()]
        assert (job_a, job_b) == ('job-A', 'job-B') and fallback.startswith('legacy-')
        assert history.track(job_a)['segments'][0]['attributes']['session_id'] == 'ride-one'
        track = history.track(fallback)['segments']
        assert [row['attributes']['blades'] for row in track] == [True, False, True]
        assert track[0]['started_at'] == 1780000000.125 and track[1]['points'][-1] == [4.5, 6.7]
    finally:
        history.close()
    second = tmp_path / 'same-journals'
    second.mkdir()
    for index, path in enumerate((events, positions)):
        assert path.read_bytes() == originals[index]
        (second / path.name).write_bytes(originals[index])
    assert import_history(second) == {'events': 2, 'points': 7}
    history = History(second / 'gateway.sqlite3')
    try:
        assert history.jobs()[-1]['job_id'] == fallback
    finally:
        history.close()


def test_multimegabyte_import_is_readable_as_one_mqtt_history_response(tmp_path):
    import shutil
    import sys
    import time
    from pathlib import Path

    if shutil.which('mosquitto') is None:
        pytest.skip('Mosquitto executable required')
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from openmower_gateway_runtime.node import Gateway

    sys.path.append(str(Path(__file__).resolve().parents[2] / 'openmower_gateway' / 'test'))
    from test_mosquitto import Broker, Mqtt, available_port

    points = [[index / 100003.0, index / 100019.0] for index in range(60_000)]
    journal(tmp_path, 'position_history/1780000000_large-job.jsonl', [{
        'type': 'new_segment', 'attributes': {'job_id': 'large-job', 'session_id': 'large-run', 'blades': True},
        'started_at': 1780000001.25, 'points': points,
    }])
    assert import_history(tmp_path) == {'events': 0, 'points': 60_000}
    port = available_port()
    # Use the simulator's broker limits on a private test port.
    config = Path(__file__).resolve().parents[1] / 'config/simulation-mosquitto.conf'
    settings, _, _ = config.read_text().partition('\nlistener ')
    broker = Broker(tmp_path / 'broker.conf', port, extra=settings + '\n')
    client = Mqtt(port)
    rclpy.init(args=['--ros-args', '-p', f'mqtt_port:={port}', '-p', f'history_path:={tmp_path / "gateway.sqlite3"}'])
    gateway = Gateway()
    executor = SingleThreadedExecutor()
    executor.add_node(gateway)
    try:
        deadline = time.monotonic() + 8.0
        sent = False
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.025)
            while not client.messages.empty():
                packet = client.messages.get_nowait()
                if not sent and packet.topic == 'availability':
                    client.rpc('position.history', 'large-result', {'job_id': 'large-job'})
                    sent = True
                if packet.topic == 'rpc/response':
                    answer = json.loads(packet.payload)
                    assert answer['id'] == 'large-result' and len(packet.payload) > 2 * 1024 * 1024
                    assert answer['result']['segments'][0]['points'] == points
                    return
        raise AssertionError('The complete MQTT track did not arrive')
    finally:
        gateway.close()
        gateway.destroy_node()
        executor.shutdown()
        rclpy.shutdown()
        client.close()
        broker.stop()
