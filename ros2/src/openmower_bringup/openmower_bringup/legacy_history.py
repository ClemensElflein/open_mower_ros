"""Import stopped ROS 1 event and position journals without altering the source."""

import datetime
import hashlib
import math
import re
import sqlite3
from pathlib import Path

from openmower_gateway_runtime.history import History
from openmower_gateway_runtime.wire import decode, encode

from .configuration import ConfigError


def records(content):
    for number, line in enumerate(content.splitlines(), start=1):
        if line.strip():
            try:
                row = decode(line.decode('utf-8'))
            except (ValueError, RecursionError) as error:
                raise ConfigError(f'Invalid JSON on line {number}') from error
            yield number, row


def numerical(value):
    return type(value) in (float, int) and abs(value) <= 1e30


def events(db, day, content):
    datetime.datetime.strptime(day, '%Y%m%d')
    count = 0
    for _, row in records(content):
        db.execute('INSERT INTO legacy_events(day, payload) VALUES (?, ?)', (day, encode(row)))
        count += 1
    return count


def track(db, stamp, job, content):
    if stamp >= 2**63 or len(job) > 128:
        raise ConfigError('Invalid job filename')
    db.execute('INSERT INTO legacy_jobs VALUES (?, ?) ON CONFLICT(job) DO UPDATE SET stamp = MIN(stamp, excluded.stamp)',
               (job, stamp))
    count, segment = 0, None
    for number, row in records(content):
        points = row.get('points') if isinstance(row, dict) else None
        if not isinstance(points, list) or not all(isinstance(point, list) and len(point) == 2
                                                   and all(numerical(axis) for axis in point) for point in points):
            raise ConfigError(f'Invalid track points on line {number}')
        if row.get('type') == 'new_segment':
            if segment is not None:
                db.execute('INSERT INTO legacy_segments(job, payload) VALUES (?, ?)', (job, encode(segment)))
            attrs = row.get('attributes')
            started_at = row.get('started_at', 0.0)
            if (not isinstance(attrs, dict) or attrs.get('job_id', '') not in ('', job)
                    or not isinstance(attrs.get('session_id', ''), str) or type(attrs.get('blades')) is not bool
                    or not numerical(started_at)):
                raise ConfigError(f'Invalid segment attributes on line {number}')
            segment = {'attributes': {'job_id': attrs.get('job_id', ''), 'session_id': attrs.get('session_id', ''),
                                      'blades': attrs['blades']}, 'started_at': started_at, 'points': points}
        elif row.get('type') == 'append_points' and segment is not None:
            segment['points'].extend(points)
        else:
            raise ConfigError(f'Invalid track record on line {number}')
        count += len(points)
    if segment is not None:
        db.execute('INSERT INTO legacy_segments(job, payload) VALUES (?, ?)', (job, encode(segment)))
    return count


def import_history(directory):
    root = Path(directory)
    sources = []
    for name, pattern, read in (
        ('event_history', r'([0-9]{8})\.jsonl', events),
        ('position_history', r'([0-9]{1,19})_(.+)\.jsonl', track),
    ):
        folder = root / name
        if folder.is_symlink():
            raise ConfigError(f'{name} must be a local directory')
        for path in sorted(folder.glob('*.jsonl')):
            match = re.fullmatch(pattern, path.name)
            if match is None or not path.is_file() or path.is_symlink():
                raise ConfigError(f'Invalid ROS 1 history member {name}/{path.name}')
            args = match.groups() if read is events else (int(match[1]), match[2])
            sources.append((path, args, read))
    if not sources:
        return None
    database = root / 'gateway.sqlite3'
    if database.is_symlink():
        raise ConfigError('gateway.sqlite3 must be a local file')
    history = History(database)
    counts = {'events': 0, 'points': 0}
    try:
        db = history.db
        with db:
            db.execute('BEGIN IMMEDIATE')
            for path, args, read in sources:
                name = str(path.relative_to(root))
                content = path.read_bytes()
                digest = hashlib.sha256(content).hexdigest()
                existing = db.execute('SELECT digest FROM legacy_history_sources WHERE name = ?', (name,)).fetchone()
                if existing:
                    if existing[0] != digest:
                        raise ConfigError(f'History journal {name} has changed since import. Use a fresh data copy.')
                    continue
                try:
                    count = read(db, *args, content)
                except (ValueError, RecursionError, sqlite3.IntegrityError) as error:
                    raise ConfigError(f'Cannot import {name}: {error}') from error
                counts['events' if read is events else 'points'] += count
                db.execute('INSERT INTO legacy_history_sources VALUES (?, ?)', (name, digest))
    except sqlite3.Error as error:
        raise ConfigError('Could not write gateway history. Stop the application and retry.') from error
    finally:
        history.close()
    return counts
