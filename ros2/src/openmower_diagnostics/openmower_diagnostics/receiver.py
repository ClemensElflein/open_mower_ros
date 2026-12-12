"""Optional OHTTP gateway and strict FULL receiver with bounded local retention."""

import argparse
from contextlib import contextmanager
import fcntl
import http.server
from pathlib import Path
import ssl
import subprocess
import threading
import time

from .full import decode_report
from .local import atomic_write, read_limited
from .privacy import FULL_RETENTION_DAYS, _https_address
from .sender import CODEC, MAX_FRAME, OHTTP_REQUEST, OHTTP_RESPONSE, read_frame, write_frame

#: Maximum age in seconds of a stored FULL report.
RETENTION_SECONDS = FULL_RETENTION_DAYS * 86400
#: Maximum number of distinct unexpired reports in the receiver vault.
MAX_REPORTS = 256


class Vault:
    """Private receiver store. No access log, source address or headers are written."""

    def __init__(self, path, *, clock=time.time):
        """Create the private report directory and select the clock for expiry checks."""
        self.root = Path(path)
        self.root.mkdir(mode=0o700, parents=True, exist_ok=True)
        self.clock = clock

    @contextmanager
    def lock(self):
        """Serialize retention and admission checks across receiver processes."""
        with (self.root / '.retention.lock').open('a') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            yield

    def expire(self):
        """Remove expired and future-dated reports while holding the vault lock."""
        now = self.clock()
        for path in self.root.glob('*.json'):
            try:
                age = now - path.stat().st_mtime
                if age < 0 or age >= RETENTION_SECONDS:
                    path.unlink()
            except FileNotFoundError:
                pass

    def accept(self, raw):
        """Validate and store a report, accepting identical retries and rejecting ID conflicts."""
        report = decode_report(raw)
        with self.lock():
            self.expire()
            path = self.root / (report['report_id'] + '.json')
            if path.exists():
                return 202 if path.read_bytes() == raw else 409
            if len(list(self.root.glob('*.json'))) >= MAX_REPORTS:
                return 503
            atomic_write(path, raw)
            return 202


def handle_oblivious(ciphertext, receiver, seed, vault, codec=CODEC):
    """Decode one OHTTP request with the codec and wrap the vault's response status."""
    with subprocess.Popen([str(codec), 'server', str(seed), receiver.netloc, receiver.path],
                          stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                          env={'PATH': '/usr/bin:/bin'}) as process:
        try:
            write_frame(process.stdin, ciphertext)
            report = read_frame(process.stdout)
            try:
                status = vault.accept(report)
            except (ValueError, RecursionError):
                status = 400
            except OSError:
                status = 503
            write_frame(process.stdin, status.to_bytes(2, 'big'))
            encrypted_response = read_frame(process.stdout, 4096)
            if process.wait(timeout=1) != 0:
                raise ValueError('Unable to complete response')
            return encrypted_response
        finally:
            if process.poll() is None:
                process.kill()
                process.wait()


def handler(receiver, seed, vault, codec):
    """Bind a request handler to the selected receiver, codec and report vault."""
    class Gateway(http.server.BaseHTTPRequestHandler):
        """Accept bounded OHTTP requests at the configured receiver path."""

        def log_message(self, *_):
            """Suppress the default access log to avoid retaining request metadata."""
            pass

        def do_POST(self):
            """Validate the request envelope and return the encrypted receiver response."""
            if self.path != receiver.path or self.headers.get('Content-Type') != OHTTP_REQUEST:
                self.send_error(404)
                return
            try:
                length = int(self.headers.get('Content-Length', 0))
                if not 0 < length <= MAX_FRAME or self.headers.get('Transfer-Encoding') is not None:
                    raise ValueError('Invalid request length')
                ciphertext = self.rfile.read(length)
                if len(ciphertext) != length:
                    raise ValueError('Incomplete request')
                response = handle_oblivious(ciphertext, receiver, seed, vault, codec)
            except (OSError, ValueError, subprocess.SubprocessError):
                self.send_error(400)
                return
            self.send_response_only(200)
            self.send_header('Content-Type', OHTTP_RESPONSE)
            self.send_header('Content-Length', str(len(response)))
            self.end_headers()
            self.wfile.write(response)

    return Gateway


class LimitedGateway(http.server.HTTPServer):
    """Bound connection waits and suppress request-specific error output."""

    def get_request(self):
        """Set a five-second timeout on the accepted connection."""
        conn, address = super().get_request()
        conn.settimeout(5)
        return conn, address

    def handle_error(self, *_):
        """Suppress default tracebacks that may expose client addresses or request data."""
        pass


def main(args=None):
    """Serve the configured TLS receiver and run periodic retention checks until shutdown."""
    parser = argparse.ArgumentParser(description='Operate an OHTTP FULL report receiver')
    parser.add_argument('--destination', required=True)
    parser.add_argument('--seed', type=Path, required=True)
    parser.add_argument('--certificate', type=Path, required=True)
    parser.add_argument('--private-key', type=Path, required=True)
    parser.add_argument('--vault', type=Path, required=True)
    parser.add_argument('--listen', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=9443)
    parser.add_argument('--codec', type=Path, default=CODEC)
    options = parser.parse_args(args)
    receiver = _https_address(options.destination)
    if len(read_limited(options.seed, 32)) != 32:
        parser.error('Receiver seed must be exactly 32 random bytes')
    vault = Vault(options.vault)
    tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    tls.load_cert_chain(options.certificate, options.private_key)
    done = threading.Event()

    def retention():
        """Expire stored reports under lock every minute, including while idle."""
        while not done.is_set():
            try:
                with vault.lock():
                    vault.expire()
            except OSError:
                pass
            done.wait(60)

    thread = threading.Thread(target=retention, daemon=True)
    thread.start()
    try:
        with LimitedGateway((options.listen, options.port), handler(receiver, options.seed, vault, options.codec)) as gateway:
            gateway.socket = tls.wrap_socket(gateway.socket, server_side=True, do_handshake_on_connect=False)
            gateway.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        done.set()
        thread.join()
    return 0
