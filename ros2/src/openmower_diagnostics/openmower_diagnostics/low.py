"""Read only coarse, bounded observations and queue encrypted DAP reports."""

import queue
import re
import secrets
import subprocess
import threading
import time

from .local import atomic_write, json_bytes, parse_json, read_limited, sync_directory
from .low_policy import CATEGORIES, FAULT_CODES, LOW_CODEC, MAX_ATTEMPTS, MAX_DAP_BYTES, WINDOW, packet_window
from .sender import local_send

#: Queued DAP filename fields in order of consent epoch, metric, window and attempts.
PACKET_NAME = re.compile(r'([a-f0-9]{32})-([a-z_]+)-(\d{1,12})-([0-2])\.dap')
#: Seconds after a collection window closes during which uploads remain eligible.
RETRY_WINDOW = WINDOW
#: Maximum observation age in seconds for inclusion in the current window.
SAMPLE_AGE = 5
#: Recoverable storage, validation and codec failures handled by the outbox.
ERRORS = (OSError, ValueError, subprocess.SubprocessError, RecursionError)


def encode_contribution(task, start, bin_number, codec=LOW_CODEC):
    """Encode one category with the local DAP tool and verify the returned window."""
    data = json_bytes({**task, 'window': start, 'bin': bin_number})
    result = subprocess.run([str(codec), 'encode'], input=data, capture_output=True, timeout=4,
                            check=True, env={'PATH': '/usr/bin:/bin'})
    if packet_window(result.stdout) != start:
        raise ValueError('DAP encoder returned a different window')
    return result.stdout


def upload_payload(metric, packet):
    """Frame a binary packet with its NUL-terminated metric name for the local worker."""
    return metric.encode('ascii') + b'\0' + packet


class LowCapture:
    """Reduce fresh observations to one binary category per enabled metric and window."""

    def __init__(self, outbox, tasks, *, clock=time.time):
        """Start collection at the current grant time within the aligned window."""
        self.outbox = outbox
        self.tasks = frozenset(tasks)
        self.clock = clock
        self.started = clock()
        self.start = int(self.started // WINDOW) * WINDOW
        self.bins = {}

    def observe(self, status):
        """Offer a completed window and fold fresh observations into the current one."""
        now = self.clock()
        start = int(now // WINDOW) * WINDOW
        if start != self.start:
            if start == self.start + WINDOW:
                self.outbox.offer(self.start, self.bins)
            self.start, self.bins = start, {}
        for source, field in (('hardware', 'motor_hot'), ('localization', 'position_valid')):
            observed = status['observations'].get(source, {})
            stamp = observed.get('at')
            if type(stamp) not in (int, float) or not max(self.started, start, now - SAMPLE_AGE) <= stamp <= now:
                continue
            if source == 'hardware':
                if observed.get('code') in FAULT_CODES:
                    self._observe('hardware_feedback', 1)
                elif observed.get('online') is True:
                    self._observe('hardware_feedback', 0)
                if observed.get('online') is True and type(observed.get(field)) is bool:
                    self._observe('esc_heat', int(observed[field]))
            elif type(observed.get(field)) is bool:
                # Keep only the worst readiness category across the window.
                self._observe('gnss_position', int(observed[field]), merge=min)

    def _observe(self, metric, bin_number, merge=max):
        """Merge a category into its enabled metric using the supplied worst-case rule."""
        if metric in self.tasks:
            self.bins[metric] = merge(self.bins.get(metric, bin_number), bin_number)


class LowOutbox:
    """No plaintext measurements at rest. The local ledger stops a reset from rebucketing."""

    def __init__(self, privacy, epoch, *, clock=time.time, encoder=encode_contribution, exchange=local_send):
        """Bind the outbox to one consent epoch and start its background worker."""
        self.privacy = privacy
        self.epoch = epoch
        self.clock = clock
        self.encoder = encoder
        self.exchange = exchange
        self.ledger = privacy.root / 'telemetry-low-windows.json'
        self.pending = queue.Queue(maxsize=1)
        self.finished = threading.Event()
        self.thread = threading.Thread(target=self._loop, name='low-telemetry-outbox', daemon=True)
        self.thread.start()

    def offer(self, start, bins):
        """Queue a copy of completed bins without blocking when the worker is busy."""
        if bins:
            try:
                self.pending.put_nowait((start, dict(bins)))
            except queue.Full:
                pass

    def close(self):
        """Signal the worker to stop and prevent further use of its grant."""
        self.finished.set()

    def _loop(self):
        """Prepare completed windows and schedule upload attempts at randomized intervals."""
        random = secrets.SystemRandom()
        next_attempt = time.monotonic() + random.uniform(60, 300)
        while not self.finished.is_set():
            wait = max(0, min(5, next_attempt - time.monotonic()))
            try:
                start, bins = self.pending.get(timeout=wait)
            except queue.Empty:
                pass
            else:
                self.prepare(start, bins)
            if time.monotonic() >= next_attempt:
                self.attempt()
                next_attempt = time.monotonic() + random.uniform(60, 300)

    def _active(self):
        """Return the current LOW deployment only while the original consent remains valid."""
        epoch, profile = self.privacy.low_grant()
        return profile if self.epoch == epoch and not self.finished.is_set() else {}

    def _window_sendable(self, start):
        """Check that an aligned window has closed and is still within its retry period."""
        elapsed = self.clock() - start
        return start > 0 and not start % WINDOW and WINDOW <= elapsed < WINDOW + RETRY_WINDOW

    def _spent(self):
        """Load the last contributed window per metric and reject a malformed ledger."""
        try:
            record = parse_json(read_limited(self.ledger, 1024))
        except FileNotFoundError:
            return {}
        if (not isinstance(record, dict) or not record.keys() <= CATEGORIES.keys() or
                any(type(window) is not int or window <= 0 or window % WINDOW for window in record.values())):
            raise ValueError('Invalid LOW contribution ledger')
        return record

    def prepare(self, start, bins):
        """Record each eligible contribution durably before queuing its encrypted packet."""
        if not self._window_sendable(start):
            return
        try:
            with self.privacy.lock():
                profile = self._active()
                if not profile:
                    return
                self.privacy.purge_low(self.epoch)
                # Each task has at most one packet for the only sendable window.
                if self.privacy.low_queue.is_dir():
                    for previous in self.privacy.low_queue.iterdir():
                        parsed = PACKET_NAME.fullmatch(previous.name)
                        if parsed and int(parsed.group(3)) != start:
                            previous.unlink(missing_ok=True)
                spent = self._spent()
                for metric in sorted(profile['tasks'].keys() & bins.keys()):
                    sample = bins[metric]
                    if (type(sample) is not int or sample not in (0, 1) or
                            start <= spent.get(metric, 0)):
                        continue
                    packet = self.encoder(profile['tasks'][metric], start, sample)
                    # Spend the window durably before accepting a packet for any send.
                    spent[metric] = start
                    atomic_write(self.ledger, json_bytes(spent))
                    atomic_write(self.privacy.low_queue / f'{self.epoch}-{metric}-{start}-0.dap', packet)
        except ERRORS:
            return

    def attempt(self):
        """Try one random eligible packet and persist the attempt count before sending."""
        try:
            with self.privacy.lock():
                profile = self._active()
                if not profile:
                    return
                self.privacy.purge_low(self.epoch)
                if not self.privacy.low_queue.is_dir():
                    return
                choices = []
                for path in self.privacy.low_queue.iterdir():
                    match = PACKET_NAME.fullmatch(path.name)
                    if match is None:
                        continue
                    epoch, metric, stamp, attempt = match.groups()
                    if epoch == self.epoch and metric in profile['tasks'] and self._window_sendable(int(stamp)):
                        choices.append((path, metric, int(stamp), int(attempt)))
                    else:
                        path.unlink(missing_ok=True)
                if not choices:
                    return
                path, metric, start, attempted = secrets.choice(choices)
                packet = read_limited(path, MAX_DAP_BYTES)
                if packet_window(packet) != start:
                    path.unlink(missing_ok=True)
                    return
                next_attempt = attempted + 1
                successor = path.with_name(f'{self.epoch}-{metric}-{start}-{next_attempt}.dap')
                path.rename(successor)
                sync_directory(successor.parent)
                accepted = False
                try:
                    accepted = self.exchange(upload_payload(metric, packet), profile['revision'])
                finally:
                    if accepted or next_attempt == MAX_ATTEMPTS:
                        successor.unlink(missing_ok=True)
        except ERRORS:
            return
