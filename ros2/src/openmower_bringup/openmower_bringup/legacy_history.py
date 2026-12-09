"""Import stopped ROS 1 event and position journals without altering the source."""

import datetime
import hashlib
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


def events(db, day, fallback_day, content):
    if day is not None:
        datetime.datetime.strptime(day, '%Y%m%d')
    count = 0
    for _, row in records(content):
        event_day = day
        if event_day is None:
            stamp = row.get('t') if isinstance(row, dict) else None
            if numerical(stamp) and 0 <= stamp < 253402214400:
                event_day = datetime.datetime.fromtimestamp(stamp).strftime('%Y%m%d')
            else:
                event_day = fallback_day
        db.execute('INSERT INTO legacy_events(day, payload) VALUES (?, ?)', (event_day, encode(row)))
        count += 1
    return count


def write_segment(db, job, stamp, segment):
    db.execute('''
        INSERT INTO legacy_jobs VALUES (?, ?) ON CONFLICT(job) DO UPDATE SET stamp = CASE
            WHEN stamp = 0 THEN excluded.stamp WHEN excluded.stamp = 0 THEN stamp ELSE MIN(stamp, excluded.stamp) END
    ''', (job, stamp))
    if segment is not None:
        db.execute('INSERT INTO legacy_segments(job, payload) VALUES (?, ?)', (job, encode(segment)))


def track(db, stamp, job, content):
    if job is not None and (stamp >= 2**63 or len(job) > 128):
        raise ConfigError('Invalid job filename')
    count, current = 0, None
    synthetic = None
    for number, row in records(content):
        points = row.get('points') if isinstance(row, dict) else None
        if not isinstance(points, list) or not all(isinstance(point, list) and len(point) == 2
                                                   and all(numerical(axis) for axis in point) for point in points):
            raise ConfigError(f'Invalid track points on line {number}')
        if row.get('type') == 'append_points' and current is not None:
            current[2]['points'].extend(points)
            count += len(points)
            continue
        if row.get('type') != 'new_segment' and not (job is None and 'mow_enabled' in row and 'start_time' in row):
            raise ConfigError(f'Invalid track record on line {number}')
        if current is not None:
            write_segment(db, *current)
        attrs = row.get('attributes', row if job is None else None)
        started_at = row.get('started_at', row.get('start_time', 0.0))
        if not isinstance(attrs, dict):
            raise ConfigError(f'Invalid segment attributes on line {number}')
        recorded_job = attrs.get('job_id', '')
        session = attrs.get('session_id', '')
        blades = attrs.get('blades', attrs.get('mow_enabled'))
        if (not isinstance(recorded_job, str) or len(recorded_job) > 128
                or (job is not None and recorded_job not in ('', job)) or not isinstance(session, str)
                or type(blades) is not bool or not numerical(started_at) or not 0 <= started_at < 2**63):
            raise ConfigError(f'Invalid segment attributes on line {number}')
        if job is None and not recorded_job and synthetic is None:
            synthetic = 'legacy-' + hashlib.sha256(encode(row).encode()).hexdigest()[:24]
        key = job or recorded_job or synthetic
        attributes = {'job_id': recorded_job, 'session_id': session, 'blades': blades}
        if job is None and not recorded_job:
            attributes['job_id'] = key
        segment = {'attributes': attributes, 'started_at': started_at, 'points': points}
        current = (key, stamp if job is not None else int(started_at), segment)
        count += len(points)
    if current is not None:
        write_segment(db, *current)
    elif job is not None:
        write_segment(db, job, stamp, None)
    return count


def import_history(directory):
    root = Path(directory)
    sources = []
    for name, read in (('events.jsonl', events), ('positions.jsonl', track)):
        path = root / name
        if path.is_symlink() or (path.exists() and not path.is_file()):
            raise ConfigError(f'{name} must be a local file')
        if path.exists():
            fallback_day = datetime.datetime.fromtimestamp(path.stat().st_mtime).strftime('%Y%m%d')
            sources.append((path, (None, fallback_day) if read is events else (None, None), read))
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
            args = (match[1], None) if read is events else (int(match[1]), match[2])
            sources.append((path, args, read))
    if not sources:
        return None
    database = root / 'gateway.sqlite3'
    if database.is_symlink():
        raise ConfigError('gateway.sqlite3 must be a local file')
    history = None
    counts = {'events': 0, 'points': 0}
    try:
        history = History(database)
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
        if history is not None:
            history.close()
    return counts
