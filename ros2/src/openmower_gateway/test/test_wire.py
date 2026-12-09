import struct
import time

import pytest

from openmower_gateway_runtime.history import History
from openmower_gateway_runtime.wire import RpcError, bson, legacy_map, parse_rpc, teleop


def test_legacy_bson_vector_fixture():
    # BSON captured for {vx: 0.25, vz: -1} with numeric wire type tags.
    payload = bytes.fromhex('1900000001767800000000000000d03f10767a00ffffffff00')
    assert bson({'vx': 0.25, 'vz': -1}) == payload
    assert teleop(payload) == (0.25, -1)
    assert teleop(bson({'vz': 0, 'vx': 1.0})) == (1, 0)
    for invalid in (
        payload[:-1], payload + b'\x00', bson({'vx': float('nan'), 'vz': 0}),
        bson({'vx': 0, 'vz': 0, 'other': 1}), bson({'vx': True, 'vz': 0}),
        b'\x05\x00\x00\x00\x00',
        struct.pack('<i', 10) + b'\x10vx\x00\x00\x00',
    ):
        with pytest.raises(ValueError):
            teleop(invalid)


def test_json_rpc_and_older_view():
    with pytest.raises(RpcError) as error:
        parse_rpc(b'{"id":"a","id":"b"}')
    assert error.value.code == -32700
    with pytest.raises(RpcError) as error:
        parse_rpc(b'{"id":5}')
    assert error.value.code == -32600
    assert parse_rpc(b'{"jsonrpc":"2.0","id":"ok","method":"rpc.ping"}')['id'] == 'ok'
    dock = {'id': 'second', 'position': {'x': 10, 'y': 10}, 'heading': 2.0}
    modern = {'selected_dock_id': 'second', 'areas': [], 'docking_stations': [
        {'id': 'first', 'position': {'x': 0, 'y': 0}, 'heading': 1.0}, dock,
    ]}
    result = legacy_map(modern)
    assert result['docking_pose'] == {'x': 10, 'y': 10, 'heading': 2.0}
    assert result['meta']['mapCenterX'] == 0
    assert result['docking_stations'] == modern['docking_stations']


def test_history_and_mutation_replay_survive_reopening(tmp_path):
    path = tmp_path / 'history.sqlite3'
    attrs = {'job_id': 'job', 'session_id': 'session', 'blades': False}
    history = History(path)
    assert history.reserve('mutation')
    history.event('STATE', {'state': 'IDLE'})
    history.point(1, 2, attrs)
    history.point(2, 3, {**attrs, 'blades': True})
    history.close()
    history = History(path)
    assert not history.reserve('mutation')
    assert history.events(None)[0]['state'] == 'IDLE'
    assert history.jobs()[0]['job_id'] == 'job'
    assert [s['points'] for s in history.track('job')['segments']] == [[[1.0, 2.0]], [[2.0, 3.0]]]
    assert history.delete_track('job', 'job') == {'deleted': 0}
    assert history.delete_track('job', '') == {'deleted': 1}
    history.db.execute('UPDATE requests SET stamp = ?', (time.time() - 8 * 86400,))
    assert history.reserve('mutation')
    history.close()
