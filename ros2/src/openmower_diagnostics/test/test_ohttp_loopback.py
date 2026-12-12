"""A TLS loopback relay forwards a real RFC 9458 envelope to the real receiver."""

from contextlib import contextmanager
import http.server
import json
import os
import socket
from pathlib import Path
import ssl
import subprocess
import threading
import time
from urllib.parse import urlsplit

import pytest

from test_low import local_profile

from openmower_diagnostics.full import make_report
from openmower_diagnostics.local import json_bytes
from openmower_diagnostics.low import encode_contribution, upload_payload
from openmower_diagnostics.low_policy import WINDOW
from openmower_diagnostics.receiver import LimitedGateway
from openmower_diagnostics.sender import (OHTTP_REQUEST, OHTTP_RESPONSE, post_oblivious, read_frame,
                                             send_dap_ohttp, send_ohttp, write_frame)


@contextmanager
def serve(tls, address, handler_type):
    """Run a temporary TLS endpoint for the duration of a wire test."""
    with LimitedGateway(address, handler_type) as server:
        server.socket = tls.wrap_socket(server.socket, server_side=True, do_handshake_on_connect=False)
        thread = threading.Thread(target=server.serve_forever)
        thread.start()
        try:
            yield server
        finally:
            server.shutdown()
            thread.join(timeout=3)


@contextmanager
def receiver_cli(tmp_path, cert, key, seed, codec):
    """Start the installed receiver on a local port for the integration test."""
    with socket.socket() as reservation:
        reservation.bind(('127.0.0.2', 0))
        port = reservation.getsockname()[1]
    receiver = urlsplit(f'https://127.0.0.2:{port}/report')
    command = Path(__file__).parents[1] / 'scripts/openmower_telemetry_receive'
    with subprocess.Popen([command, '--destination', receiver.geturl(), '--certificate', cert,
                           '--private-key', key, '--seed', seed, '--vault', tmp_path / 'vault',
                           '--listen', '127.0.0.2', '--port', str(port), '--codec', codec],
                          stdout=subprocess.PIPE, stderr=subprocess.PIPE) as process:
        try:
            until = time.monotonic() + 5
            while process.poll() is None and time.monotonic() < until:
                try:
                    with socket.create_connection(('127.0.0.2', port), timeout=0.1):
                        break
                except OSError:
                    time.sleep(0.05)
            else:
                stderr = process.stderr.read().decode() if process.poll() is not None else ''
                raise AssertionError(f'FULL receiver CLI could not start: {stderr}')
            yield receiver
        finally:
            process.terminate()
            _, stderr = process.communicate(timeout=3)
            assert not stderr


def test_ciphertext_only_at_relay_and_receiver_schema(tmp_path, capsys):
    """Check that only the receiver sees and validates the report contents."""
    codec = os.environ.get('OPENMOWER_TEST_OHTTP_CODEC')
    if not codec:
        pytest.skip('Build the optional codec and set OPENMOWER_TEST_OHTTP_CODEC')
    codec = Path(codec).absolute()
    key, cert, seed = [tmp_path / name for name in ('key.pem', 'cert.pem', 'seed')]
    seed.write_bytes(os.urandom(32))
    subprocess.run(['openssl', 'req', '-x509', '-nodes', '-newkey', 'rsa:2048', '-keyout', str(key),
                    '-out', str(cert), '-days', '1', '-subj', '/CN=localhost', '-addext',
                    'subjectAltName=IP:127.0.0.1,IP:127.0.0.2'], check=True, capture_output=True)
    tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    tls.load_cert_chain(cert, key)
    trust = ssl.create_default_context(cafile=str(cert))
    key_config = subprocess.check_output([codec, 'key', seed], text=True).strip()
    vault = tmp_path / 'vault'
    captured = []
    envelope = {'areas': [{'properties': {'type': 'mow', 'name': 'SECRET PLACE'}, 'id': 'SECRET JOB',
                           'outline': [{'x': 1, 'y': 1}, {'x': 2, 'y': 1}, {'x': 2, 'y': 2}]}],
                'docking_stations': [], 'datum': [53.2345, 12.3456]}
    report = make_report(envelope, [{'kind': 'cut', 'points': [[1, 1], [2, 1]]}],
                         [{'point': [1, 1], 'heading': 0, 'at': 17.0},
                          {'point': [2, 1], 'heading': 0, 'at': 19.0}], [], 17.0)
    raw = json_bytes(report)

    class Relay(http.server.BaseHTTPRequestHandler):
        """Forward encrypted requests and retain the view available to the relay."""

        def log_message(self, *_):
            """Suppress HTTP server logs in the test output."""
            pass

        def do_POST(self):
            """Forward the opaque request to the receiver and return its reply."""
            assert self.path == '/relay'
            assert self.headers['Content-Type'] == OHTTP_REQUEST
            body = self.rfile.read(int(self.headers['Content-Length']))
            captured.append((dict(self.headers), body))
            answer = post_oblivious(receiver, body, tls=trust)
            self.send_response_only(200)
            self.send_header('Content-Type', OHTTP_RESPONSE)
            self.send_header('Content-Length', str(len(answer)))
            self.end_headers()
            self.wfile.write(answer)

    with receiver_cli(tmp_path, cert, key, seed, codec) as receiver:
        with serve(tls, ('127.0.0.1', 0), Relay) as relay:
            profile = {'relay': f'https://127.0.0.1:{relay.server_port}/relay', 'receiver': receiver.geturl(),
                       'key_config': key_config}
            post = lambda url, payload: post_oblivious(url, payload, tls=trust)
            assert send_ohttp(profile, raw, codec=codec, post=post)
            assert send_ohttp(profile, raw, codec=codec, post=post)
    assert len(captured) == 2
    headers, ciphertext = captured[0]
    assert set(headers) == {'Host', 'Content-Type', 'Content-Length'}
    assert len(ciphertext) == len(captured[1][1]) > 512 * 1024
    assert ciphertext != captured[1][1]
    assert report['report_id'].encode() not in ciphertext and b'53.2345' not in ciphertext
    assert len(list(vault.glob('*.json'))) == 1
    stored = (vault / f"{report['report_id']}.json").read_bytes()
    assert json.loads(stored) == report
    assert b'SECRET' not in stored and b'53.2345' not in stored
    assert capsys.readouterr().err == ''


def test_low_dap_wire_uses_ciphertext_only_relay(tmp_path):
    """Check that the relay sees neither the metric name nor its contribution."""
    codec = os.environ.get('OPENMOWER_TEST_OHTTP_CODEC')
    low = os.environ.get('OPENMOWER_TEST_LOW_CODEC')
    if not codec or not low:
        pytest.skip('Build both optional codecs and set OPENMOWER_TEST_OHTTP_CODEC and OPENMOWER_TEST_LOW_CODEC')
    key, cert, seed = [tmp_path / name for name in ('key.pem', 'cert.pem', 'seed')]
    seed.write_bytes(os.urandom(32))
    subprocess.run(['openssl', 'req', '-x509', '-nodes', '-newkey', 'rsa:2048', '-keyout', str(key),
                    '-out', str(cert), '-days', '1', '-subj', '/CN=localhost', '-addext',
                    'subjectAltName=IP:127.0.0.1,IP:127.0.0.2'], check=True, capture_output=True)
    tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    tls.load_cert_chain(cert, key)
    trust = ssl.create_default_context(cafile=str(cert))
    key_config = subprocess.check_output([codec, 'key', seed], text=True).strip()
    profile = local_profile()
    task = profile['tasks']['esc_heat']
    start = WINDOW * 20000
    packet = encode_contribution(task, start, 1, codec=low)
    captured = []
    received = []

    def reply(handler, answer):
        """Return a framed gateway response to the test client."""
        handler.send_response_only(200)
        handler.send_header('Content-Type', OHTTP_RESPONSE)
        handler.send_header('Content-Length', str(len(answer)))
        handler.end_headers()
        handler.wfile.write(answer)

    class Leader(http.server.BaseHTTPRequestHandler):
        """Terminate the test exchange and inspect the DAP upload at the receiver."""

        def log_message(self, *_):
            """Keep the gateway quiet during the loopback exchange."""
            pass

        def do_POST(self):
            """Process the encapsulated DAP request at the test gateway."""
            assert self.path == '/dap/oblivious'
            body = self.rfile.read(int(self.headers['Content-Length']))
            inner_path = f'/dap/tasks/{task["task"]}/reports'
            with subprocess.Popen([codec, 'dap-server', seed, gateway.netloc, inner_path],
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE) as process:
                write_frame(process.stdin, body)
                received.append(read_frame(process.stdout))
                write_frame(process.stdin, (201).to_bytes(2, 'big'))
                answer = read_frame(process.stdout)
                assert process.wait(timeout=2) == 0
            reply(self, answer)

    class Relay(http.server.BaseHTTPRequestHandler):
        """Capture the headers and body visible between the client and the DAP gateway."""

        def log_message(self, *_):
            """Suppress request logs from the test relay."""
            pass

        def do_POST(self):
            """Record the relay view and forward the body without decoding it."""
            body = self.rfile.read(int(self.headers['Content-Length']))
            captured.append((dict(self.headers), body))
            reply(self, post_oblivious(gateway, body, tls=trust))

    with serve(tls, ('127.0.0.2', 0), Leader) as leader:
        gateway = urlsplit(f'https://127.0.0.2:{leader.server_port}/dap/oblivious')
        with serve(tls, ('127.0.0.1', 0), Relay) as relay:
            profile.update(leader=f'https://{gateway.netloc}/dap',
                           relay=f'https://127.0.0.1:{relay.server_port}/relay', key_config=key_config)
            post = lambda url, payload: post_oblivious(url, payload, tls=trust)
            for _ in range(2):
                assert send_dap_ohttp(profile, upload_payload('esc_heat', packet),
                                     codec=codec, post=post, now=start + WINDOW + 60)
    assert received == [packet, packet]
    assert set(captured[0][0]) == {'Host', 'Content-Type', 'Content-Length'}
    assert len(captured[0][1]) == len(captured[1][1]) > 8192
    assert captured[0][1] != captured[1][1]
    assert packet[:16] not in captured[0][1]
    assert b'esc_heat' not in captured[0][1]
