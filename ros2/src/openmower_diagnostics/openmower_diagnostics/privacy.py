"""Local consent and queue shared by the app, CLI and diagnostics node."""

from contextlib import contextmanager
import fcntl
import hashlib
import os
from pathlib import Path
import re
import secrets
import stat
import time
from urllib.parse import urlsplit

import yaml

from .full import MAX_REPORT_BYTES, decode_report, make_report
from .local import atomic_write, json_bytes, parse_json, read_config, read_limited, sync_directory
from .low_policy import CATEGORIES, LOW_CODEC, MIN_BATCH, MIN_CELL, WINDOW, low_deployment, root_deployment

#: Telemetry preferences ordered by increasing disclosure.
LEVELS = ('NONE', 'LOW', 'FULL')
#: Root-managed policy for the FULL receiver and relay.
DEPLOYMENT = Path('/etc/openmower/telemetry-deployment.json')
#: Private Unix socket for handing prepared payloads to the delivery worker.
SENDER_SOCKET = Path('/run/openmower-telemetry/worker.sock')
#: Maximum number of pending FULL reports for one consent epoch.
QUEUE_LIMIT = 4
#: Maximum file age in seconds for either local delivery queue.
QUEUE_LIFETIME = 24 * 60 * 60
#: Receiver retention period in days for individual FULL reports.
FULL_RETENTION_DAYS = 14
#: Retention period in days disclosed for aggregated LOW data.
LOW_RETENTION_DAYS = 90
#: Validity of a local review confirmation in seconds.
PREVIEW_LIFETIME = 15 * 60


def preference(config):
    """Return the configured level, falling back to NONE for missing or unknown values."""
    setting = config.get('telemetry', {})
    level = setting.get('level') if isinstance(setting, dict) else None
    return level if level in LEVELS else 'NONE'


def _read_record(path, limit=2048):
    """Load a bounded local JSON object or return an empty record on failure."""
    try:
        value = parse_json(read_limited(path, limit))
        return value if isinstance(value, dict) else {}
    except (OSError, ValueError, RecursionError):
        return {}


def _https_address(text):
    """Parse an HTTPS deployment URL with a fixed path and a valid host and port."""
    if not isinstance(text, str) or not re.fullmatch(r'https://[A-Za-z0-9.:-]+/[a-zA-Z0-9_/.-]+', text):
        raise ValueError('The deployment needs an HTTPS destination and fixed path')
    address = urlsplit(text)
    if (address.port is not None and not 1 <= address.port <= 65535) or not address.hostname:
        raise ValueError('Invalid HTTPS destination')
    return address


def deployment(path=DEPLOYMENT):
    """Only deployment-owned policy can qualify a project transport."""
    try:
        value, revision = root_deployment(path)
        if set(value) != {'schema', 'protocol', 'relay', 'receiver', 'relay_operator', 'receiver_operator', 'key_config'}:
            return {}
        if value['schema'] != 1 or value['protocol'] != 'RFC9458':
            return {}
        relay, receiver = (_https_address(value[key]) for key in ('relay', 'receiver'))
        operators = (value['relay_operator'], value['receiver_operator'])
        if (relay.hostname == receiver.hostname or
                not all(isinstance(item, str) and 1 <= len(item.strip()) <= 80 for item in operators) or
                operators[0].strip().casefold() == operators[1].strip().casefold() or
                re.fullmatch(r'(?:[\da-fA-F]{2}){16,1024}', value['key_config']) is None):
            return {}
        return {**value, 'revision': revision}
    except (OSError, ValueError, TypeError, RecursionError):
        return {}


class Privacy:
    """Coordinate local preferences, reviewed deployments and per-grant delivery queues."""

    def __init__(self, config_path, data_dir, map_path=None):
        """Locate settings, preview records, consent and queues without creating state."""
        self.config = Path(config_path)
        self.root = Path(data_dir) / 'run'
        self.map = Path(map_path) if map_path else Path(data_dir) / 'map.json'
        self.consent = self.root / 'telemetry-consent.json'
        self.review = self.root / 'telemetry-preview.json'
        self.queue = self.root / 'telemetry-pending'
        self.low_queue = self.root / 'telemetry-low-pending'

    @contextmanager
    def lock(self):
        """Serialize consent, queue and send operations with configuration writes."""
        # The configuration writer uses this same lock. Hold it across a send
        # grant so completion of an opt-out orders after any in-flight send.
        with self.config.with_name('.' + self.config.name + '.lock').open('a') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            yield

    def _settings(self):
        """Return the level and file identity used to bind a preview to current settings."""
        try:
            raw, config = read_config(self.config)
            metadata = self.config.stat()
            digest = hashlib.sha256(raw).hexdigest()
            identity = [metadata.st_ino, metadata.st_mtime_ns, metadata.st_ctime_ns, digest]
            return preference(config), identity
        except (OSError, ValueError, RecursionError):
            return 'NONE', None

    def _profile(self, level):
        """Resolve the deployment policy for the requested sharing level."""
        if level == 'FULL':
            return deployment()
        if level == 'LOW':
            return low_deployment(_https_address)
        return {}

    def _grant(self, level):
        """Return the permitted review generation and freshly validated deployment."""
        configured, identity = self._settings()
        if configured != level or not identity:
            return None, {}
        record = _read_record(self.consent)
        if record.get('level') != level:
            return None, {}
        if level == 'LOW' and not LOW_CODEC.is_file():
            return None, {}
        profile = self._profile(level)
        if not profile or record.get('deployment') != profile['revision']:
            return None, {}
        epoch = record.get('epoch')
        if not isinstance(epoch, str) or not re.fullmatch(r'[0-9a-f]{32}', epoch):
            return None, {}
        return epoch, profile

    def grant(self):
        """Check whether FULL capture and delivery have a current consent epoch."""
        return self._grant('FULL')

    def low_grant(self):
        """Check LOW consent, deployment policy and local encoder availability."""
        return self._grant('LOW')

    def describe(self):
        """Summarize configured and effective sharing levels, destinations and retention."""
        level, _ = self._settings()
        epoch, profile = self._grant(level) if level != 'NONE' else (None, {})
        return {'schema': 1, 'level': level, 'outbound_level': level if epoch else 'NONE',
                'destination': profile.get('receiver'), 'relay': profile.get('relay'),
                'aggregators': [profile['leader'], profile['helper']] if epoch and level == 'LOW' else [],
                'low_availability': 'qualified' if epoch and level == 'LOW' else 'withheld_until_reviewed',
                'expiry': {'pending_hours': 24, 'received_full_days': FULL_RETENTION_DAYS,
                           'aggregate_low_days': LOW_RETENTION_DAYS}}

    def preview(self, level):
        """Show what a level can share and issue a time-limited review token for opt-in."""
        if level not in LEVELS:
            raise ValueError('Choose NONE, LOW or FULL')
        profile = self._profile(level)
        status = self.describe()
        status.update(preview_level=level, destination=profile.get('receiver'), relay=profile.get('relay'),
                      limitations=['Reports already delivered cannot be recalled.'])
        if level == 'LOW':
            status['contents'] = 'Approved fault totals and coarse bands from independently aggregated large batches.'
            status['aggregators'] = [profile['leader'], profile['helper']] if profile else []
            status['metrics'] = {key: CATEGORIES[key] for key in CATEGORIES
                                 if not profile or key in profile['tasks']}
            status['thresholds'] = {'reports': MIN_BATCH, 'per_cell': MIN_CELL, 'window_seconds': WINDOW}
            status['availability'] = ('Configured independent aggregators'
                                      if profile and LOW_CODEC.is_file() else
                                      'Withheld. Secure aggregation or its local encoder is unavailable.')
        elif level == 'FULL':
            status['contents'] = ('Actual boundaries, holes, docks, accepted cutting and transit paths, driven trace, '
                                  'relative time, measured blade and mission transitions, and approved fault codes.')
            status['limitations'].append('A distinctive transformed outline can still identify a property.')
            status['availability'] = ('Configured independent relay' if profile else 'Withheld. No qualified receiver.')
            epoch, _ = self.grant()
            status['report'] = self.pending_preview(epoch)
            if status['report'] is None:
                try:
                    document = parse_json(read_limited(self.map, 4 * 1024 * 1024))
                    status['report'] = make_report(document, [], [], [], 0, preview=True)
                    status['limitations'].append('The map is a local preview. New runs will supply the path and trace.')
                except (OSError, ValueError, KeyError, TypeError, AttributeError, RecursionError):
                    pass
        else:
            status['contents'] = 'Project sharing is off.'
        with self.lock():
            _, identity = self._settings()
            if level != 'NONE':
                token = secrets.token_urlsafe(24)
                atomic_write(self.review, json_bytes({'expires': time.time() + PREVIEW_LIFETIME,
                                                      'level': level, 'config': identity, 'token': token,
                                                      'deployment': profile.get('revision')}))
                status['confirmation'] = token
        return status

    def pending_preview(self, epoch):
        """Return the first queued FULL report for this epoch if it passes validation."""
        if epoch is None:
            return None
        try:
            for path in self.reports(epoch):
                return decode_report(read_limited(path, MAX_REPORT_BYTES))
        except (OSError, ValueError, RecursionError):
            pass
        return None

    def set_level(self, level, confirmation=None):
        """Apply a reviewed preference change and discard data tied to superseded consent."""
        if level not in LEVELS:
            raise ValueError('Choose NONE, LOW or FULL')
        with self.lock():
            _, config = read_config(self.config)
            if type(config.get('schema_version')) is not int or config['schema_version'] != 3:
                raise ValueError('Expected configuration schema_version 3')
            existing, identity = self._settings()
            profile = self._profile(level)
            if existing == level and level != 'NONE' and self._grant(level)[0] and confirmation is None:
                return self.describe()
            increasing = LEVELS.index(level) > LEVELS.index(existing)
            decreasing = LEVELS.index(level) < LEVELS.index(existing)
            reviewed = _read_record(self.review) if level != 'NONE' else {}
            expires = reviewed.get('expires')
            token = reviewed.get('token')
            confirmed = (
                reviewed.get('level') == level and reviewed.get('config') == identity and
                reviewed.get('deployment') == profile.get('revision') and
                type(expires) in (int, float) and time.time() <= expires <= time.time() + PREVIEW_LIFETIME and
                isinstance(token, str) and isinstance(confirmation, str) and secrets.compare_digest(confirmation, token)
            )
            if (increasing or (level != 'NONE' and profile and not decreasing)) and not confirmed:
                raise ValueError('Preview this level, then confirm the current preview to enable it')
            # Invalidate the previous generation before anything can become eligible.
            self._revoke()
            self.purge()
            self.purge_low()
            config['telemetry'] = {**(config['telemetry'] if isinstance(config.get('telemetry'), dict) else {}),
                                   'level': level}
            atomic_write(self.config, yaml.safe_dump(config, sort_keys=False, allow_unicode=True).encode())
            self.review.unlink(missing_ok=True)
            if confirmed and profile and (level == 'FULL' or LOW_CODEC.is_file()):
                atomic_write(self.consent, json_bytes({'level': level,
                                                       'deployment': profile['revision'],
                                                       'epoch': secrets.token_hex(16)}))
            return self.describe()

    def _revoke(self):
        """Remove the consent record and sync the deletion before further queue changes."""
        try:
            self.consent.unlink()
        except FileNotFoundError:
            return
        sync_directory(self.root)

    def reports(self, epoch):
        """List unexpired regular FULL report files with remaining attempts for this epoch."""
        if epoch is None or not self.queue.is_dir():
            return []
        now = time.time()
        files = []
        for path in self.queue.glob(epoch + '-*.json'):
            try:
                entry = path.stat(follow_symlinks=False)
                if (re.fullmatch(r'[0-9a-f]{32}-[0-9a-f]{32}-[0-2]\.json', path.name) and
                        stat.S_ISREG(entry.st_mode) and 0 <= now - entry.st_mtime <= QUEUE_LIFETIME):
                    files.append(path)
            except OSError:
                continue
        return sorted(files, key=lambda path: path.name)

    def purge(self, epoch=None):
        """Remove ineligible FULL files, clearing the queue entirely when no epoch is given."""
        if not self.queue.is_dir():
            return
        keep = set(self.reports(epoch))
        for path in self.queue.iterdir():
            if path not in keep and (path.is_file() or path.is_symlink()):
                path.unlink(missing_ok=True)
        if epoch is None and not any(self.queue.iterdir()):
            self.queue.rmdir()

    def prepare(self, epoch, report):
        """Validate and queue a FULL report only if its grant remains active and space allows."""
        data = json_bytes(report)
        decode_report(data)
        with self.lock():
            active, _ = self.grant()
            self.purge(active)
            if active is None or active != epoch:
                return False
            if len(self.reports(active)) >= QUEUE_LIMIT:
                return False
            atomic_write(self.queue / f'{epoch}-{report["report_id"]}-0.json', data)
            return True

    def purge_low(self, epoch=None):
        """Drop expired LOW files and packets outside the supplied consent epoch."""
        if not self.low_queue.is_dir():
            return
        now = time.time()
        prefix = epoch + '-' if epoch else None
        for path in self.low_queue.iterdir():
            try:
                metadata = path.stat(follow_symlinks=False)
                if (prefix and path.name.startswith(prefix) and stat.S_ISREG(metadata.st_mode) and
                        0 <= now - metadata.st_mtime <= QUEUE_LIFETIME):
                    continue
                if stat.S_ISREG(metadata.st_mode) or stat.S_ISLNK(metadata.st_mode):
                    path.unlink(missing_ok=True)
            except FileNotFoundError:
                continue
        if epoch is None and not any(self.low_queue.iterdir()):
            self.low_queue.rmdir()

    def reconcile(self):
        """Remove queued data and consent no longer covered by an active grant."""
        # Default NONE is read-only and creates no spool directory or worker.
        if self.queue.exists() or self.low_queue.exists() or self.consent.exists():
            with self.lock():
                epoch, _ = self.grant()
                low_epoch, _ = self.low_grant()
                self.purge(epoch)
                self.purge_low(low_epoch)
                if epoch is None and low_epoch is None:
                    self._revoke()
                return epoch or low_epoch
        return None
