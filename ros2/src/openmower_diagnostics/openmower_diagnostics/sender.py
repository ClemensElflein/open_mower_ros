"""Bounded local delivery scheduler and socket-activated OHTTP sender."""

import http.client
import os
from pathlib import Path
import queue
import secrets
import signal
import socket
import ssl
import subprocess
import threading
import time

from .full import MAX_REPORT_BYTES, decode_report
from .local import read_limited, sync_directory
from .privacy import SENDER_SOCKET, _https_address, deployment

CODEC = '/usr/local/bin/openmower-telemetry-codec'
MAX_FRAME = 512 * 1024 + 4096
MAX_ATTEMPTS = 3
OHTTP_REQUEST = 'message/ohttp-req'
OHTTP_RESPONSE = 'message/ohttp-res'


def read_frame(stream, limit=MAX_FRAME):
    size = stream.read(4)
    if len(size) != 4:
        raise ValueError('Missing frame size')
    length = int.from_bytes(size, 'big')
    if length > limit:
        raise ValueError('Frame exceeds byte limit')
    data = stream.read(length)
    if len(data) != length:
        raise ValueError('Incomplete frame')
    return data


def write_frame(stream, data):
    stream.write(len(data).to_bytes(4, 'big'))
    stream.write(data)
    stream.flush()


def post_oblivious(relay, ciphertext, timeout=4, tls=None):
    connection = http.client.HTTPSConnection(relay.hostname, relay.port, timeout=timeout,
                                             context=tls or ssl.create_default_context())
    try:
        # A fixed relay path and type carry only the padded OHTTP ciphertext.
        connection.putrequest('POST', relay.path, skip_accept_encoding=True)
        connection.putheader('Content-Type', OHTTP_REQUEST)
        connection.putheader('Content-Length', str(len(ciphertext)))
        connection.endheaders(ciphertext)
        with connection.getresponse() as response:
            if response.status != 200 or response.getheader('Content-Type') != OHTTP_RESPONSE:
                return None
            body = response.read(4097)
            return body if 0 < len(body) <= 4096 else None
    finally:
        connection.close()


def send_ohttp(profile, report, *, codec=CODEC, post=post_oblivious):
    decode_report(report)
    receiver = _https_address(profile['receiver'])
    relay = _https_address(profile['relay'])
    if receiver.hostname == relay.hostname:
        return False
    with subprocess.Popen([str(codec), 'client', profile['key_config'], receiver.netloc, receiver.path],
                          stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                          env={'PATH': '/usr/bin:/bin'}) as process:
        try:
            write_frame(process.stdin, report)
            ciphertext = read_frame(process.stdout)
            answer = post(relay, ciphertext)
            if answer is None:
                return False
            write_frame(process.stdin, answer)
            return read_frame(process.stdout, 2) == b'\x00\xca' and process.wait(timeout=1) == 0
        finally:
            if process.poll() is None:
                process.kill()
                process.wait()


def local_send(report, revision, path=SENDER_SOCKET):
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as conn:
        conn.settimeout(12)
        conn.connect(str(path))
        with conn.makefile('rwb') as stream:
            write_frame(stream, revision.encode('ascii') + report)
            return stream.read(1) == b'1'


class Outbox:
    """Started only after an active consent and qualified receiver have been observed."""

    def __init__(self, privacy, epoch, *, exchange=local_send):
        self.privacy = privacy
        self.epoch = epoch
        self.exchange = exchange
        self.finished = threading.Event()
        self.pending = queue.Queue(maxsize=1)
        self.thread = threading.Thread(target=self._loop, name='telemetry-outbox', daemon=True)
        self.thread.start()

    def offer(self, report):
        try:
            self.pending.put_nowait(report)
        except queue.Full:
            pass

    def close(self):
        self.finished.set()

    def _loop(self):
        random = secrets.SystemRandom()
        next_attempt = time.monotonic() + random.uniform(60, 300)
        while not self.finished.is_set():
            wait = max(0, min(5, next_attempt - time.monotonic()))
            try:
                report = self.pending.get(timeout=wait)
            except queue.Empty:
                pass
            else:
                try:
                    self.privacy.prepare(self.epoch, report)
                except (OSError, ValueError, RecursionError):
                    pass
            if time.monotonic() >= next_attempt:
                self.attempt()
                next_attempt = time.monotonic() + random.uniform(60, 300)

    def attempt(self):
        try:
            with self.privacy.lock():
                epoch, profile = self.privacy.grant()
                self.privacy.purge(epoch)
                if self.finished.is_set() or epoch is None or epoch != self.epoch:
                    return
                reports = self.privacy.reports(epoch)
                if not reports:
                    return
                path = reports[0]
                report = read_limited(path, MAX_REPORT_BYTES)
                decode_report(report)
                # Record the attempt before sending. A crash or restart spends
                # that attempt; it cannot reset the retry limit.
                stem, attempt = path.stem.rsplit('-', 1)
                count = int(attempt) + 1
                successor = path.with_name(f'{stem}-{count}.json')
                path.rename(successor)
                sync_directory(successor.parent)
                accepted = False
                try:
                    accepted = self.exchange(report, profile['revision'])
                finally:
                    if accepted or count >= MAX_ATTEMPTS:
                        successor.unlink(missing_ok=True)
        except (OSError, ValueError, RecursionError):
            return


def main():
    # systemd connects stdin and stdout to the private Unix socket. The service
    # sees one prepared report and deployment policy, with no mower config/data.
    if not Path(CODEC).is_file() or not deployment():
        return 2
    signal.alarm(12)
    try:
        with socket.socket(fileno=os.dup(0)) as conn:
            if conn.family != socket.AF_UNIX:
                return 2
            with conn.makefile('rwb') as stream:
                raw = read_frame(stream, MAX_REPORT_BYTES + 64)
                profile = deployment()
                accepted = (bool(profile) and raw[:64] == profile['revision'].encode('ascii') and
                            send_ohttp(profile, raw[64:]))
                stream.write(b'1' if accepted else b'0')
                stream.flush()
    except (OSError, ValueError, KeyError, subprocess.SubprocessError, http.client.HTTPException, RecursionError):
        return 2
    finally:
        signal.alarm(0)
    return 0
