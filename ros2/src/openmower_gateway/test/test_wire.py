import time

import pytest

from openmower_gateway_runtime.history import History
from openmower_gateway_runtime.wire import RpcError, parse_rpc, parse_teleop


def test_json_rpc_validates_ids():
    """Check which request identifiers the JSON-RPC decoder accepts."""
    with pytest.raises(RpcError) as error:
        parse_rpc(b'{"id":"a","id":"b"}')
    assert error.value.code == -32700
    with pytest.raises(RpcError) as error:
        parse_rpc(b'{"id":5}')
    assert error.value.code == -32600
    assert parse_rpc(b'{"jsonrpc":"2.0","id":"ok","method":"rpc.ping"}')['id'] == 'ok'


def test_joystick_requires_two_numeric_axes_within_unit_range():
    """Reject malformed BSON, extra data and invalid joystick values."""
    move = bytes.fromhex('1d00000001767800000000000000e03f01767a00000000000000e8bf00')
    assert parse_teleop(move) == (0.5, -0.75)
    for malformed in (
        move[:-1], move + b'\x00', move.replace(b'vz', b'vx'),
        bytes.fromhex('15000000107678000200000010767a000000000000'),
        bytes.fromhex('1d00000001767800000000000000f87f01767a00000000000000e8bf00'),
    ):
        with pytest.raises(ValueError):
            parse_teleop(malformed)


def test_history_and_mutation_replay_survive_reopening(tmp_path):
    """Check persisted history and duplicate request handling across a database reopen."""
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
