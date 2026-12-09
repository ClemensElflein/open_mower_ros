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
