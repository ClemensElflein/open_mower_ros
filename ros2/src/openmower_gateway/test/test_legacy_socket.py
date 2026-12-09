import queue

import pytest

from openmower_gateway_runtime.transport import RemoteSocket
from openmower_gateway_runtime.wire import bson, teleop


def test_legacy_websocket_binary_bson_and_disconnect():
    client = pytest.importorskip('websockets.sync.client')
    inbound = queue.Queue()
    server = RemoteSocket('127.0.0.1', 0, inbound.put_nowait)
    port = server.server.socket.getsockname()[1]
    try:
        with client.connect(f'ws://127.0.0.1:{port}', proxy=None) as websocket:
            websocket.send('text frames are ignored')
            websocket.send(bson({'vx': 0.25, 'vz': -0.5}))
            packet = inbound.get(timeout=2)
            assert packet.topic == 'teleop'
            assert teleop(packet.payload) == (0.25, -0.5)
            assert packet.source.valid(packet.generation)
        with client.connect(f'ws://127.0.0.1:{port}', proxy=None) as websocket:
            websocket.send(bson({'vx': 0, 'vz': 0}))
            second = inbound.get(timeout=2)
            assert second.source is not packet.source
            assert not packet.source.valid(packet.generation)
            assert teleop(second.payload) == (0, 0)
    finally:
        server.close()
