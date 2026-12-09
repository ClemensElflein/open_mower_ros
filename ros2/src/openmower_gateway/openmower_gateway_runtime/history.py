"""Bounded local event and position history in the existing MQTT response shapes."""

import datetime
import hashlib
import pathlib
import sqlite3
import time
import uuid

from .wire import MAX_HISTORY_RESPONSE, RpcError, decode, encode

HISTORY_LIMIT = 5000
REPLAY_LIMIT = 4096
REPLAY_SECONDS = 7 * 86400


class History:
    def __init__(self, path):
        if path != ':memory:':
            path = pathlib.Path(path).expanduser()
            path.parent.mkdir(parents=True, mode=0o700, exist_ok=True)
            path.touch(mode=0o600, exist_ok=True)
        self.db = sqlite3.connect(path, timeout=0.05)
        self.db.executescript('''
            CREATE TABLE IF NOT EXISTS events(seq INTEGER PRIMARY KEY, day TEXT, payload TEXT);
            CREATE TABLE IF NOT EXISTS points(
                seq INTEGER PRIMARY KEY, stamp INTEGER, job TEXT, attrs TEXT, x REAL, y REAL);
            CREATE TABLE IF NOT EXISTS requests(id TEXT PRIMARY KEY, stamp REAL);
            CREATE TABLE IF NOT EXISTS active_outing(
                slot INTEGER PRIMARY KEY CHECK(slot = 1), mission TEXT, job TEXT, sequence TEXT, session TEXT);

            CREATE TABLE IF NOT EXISTS legacy_history_sources(name TEXT PRIMARY KEY, digest TEXT NOT NULL);
            CREATE TABLE IF NOT EXISTS legacy_events(seq INTEGER PRIMARY KEY, day TEXT, payload TEXT);
            CREATE TABLE IF NOT EXISTS legacy_jobs(job TEXT PRIMARY KEY, stamp INTEGER);
            CREATE TABLE IF NOT EXISTS legacy_segments(
                seq INTEGER PRIMARY KEY, job TEXT REFERENCES legacy_jobs(job), payload TEXT);
        ''')

    def close(self):
        self.db.close()

    def reserve(self, request_id):
        """Reserve an identified mutation before dispatch, across both broker connections."""
        key = hashlib.sha256(request_id.encode()).hexdigest()
        now = time.time()
        with self.db:
            self.db.execute('DELETE FROM requests WHERE stamp < ?', (now - REPLAY_SECONDS,))
            if self.db.execute('SELECT 1 FROM requests WHERE id = ?', (key,)).fetchone():
                return False
            if self.db.execute('SELECT COUNT(*) FROM requests').fetchone()[0] >= REPLAY_LIMIT:
                # Keep the existing replay window intact under heavy write traffic.
                return False
            self.db.execute('INSERT INTO requests VALUES (?, ?)', (key, now))
        return True

    def sync_outing(self, mission, job, sequence):
        identity = (mission, job, str(sequence))
        with self.db:
            self.db.execute('BEGIN IMMEDIATE')
            stored = self.db.execute('SELECT mission, job, sequence, session FROM active_outing WHERE slot = 1').fetchone()
            if mission and job and sequence:
                if stored and stored[:3] == identity:
                    return stored[3]
                session = uuid.uuid4().hex
                self.db.execute('INSERT OR REPLACE INTO active_outing VALUES (1, ?, ?, ?, ?)', (*identity, session))
                return session
            self.db.execute('DELETE FROM active_outing WHERE slot = 1')
        return ''

    def event(self, kind, attributes):
        now = time.time()
        event = {'id': uuid.uuid4().hex, 't': now, 'type': kind, **attributes}
        day = datetime.datetime.fromtimestamp(now).strftime('%Y%m%d')
        with self.db:
            self.db.execute('INSERT INTO events(day, payload) VALUES (?, ?)', (day, encode(event)))
            self._prune('events')
        return event

    def point(self, x, y, attributes):
        if attributes['job_id'] and attributes['session_id']:
            with self.db:
                self.db.execute('INSERT INTO points(stamp, job, attrs, x, y) VALUES (?, ?, ?, ?, ?)',
                                (int(time.time()), attributes['job_id'], encode(attributes), x, y))
                self._prune('points')

    def _prune(self, table):
        self.db.execute(
            f'DELETE FROM {table} WHERE seq <= (SELECT MAX(seq) - ? FROM {table})', (HISTORY_LIMIT,),
        )

    def events(self, date):
        if date is None:
            date = datetime.datetime.now().strftime('%Y%m%d')
        size = self.db.execute(
            'SELECT SUM(length(CAST(payload AS BLOB)) + 1) FROM ('
            'SELECT payload FROM legacy_events WHERE day = ? UNION ALL SELECT payload FROM events WHERE day = ?)',
            (date, date),
        ).fetchone()[0]
        self.check_size(size)
        return [decode(row[0]) for row in self.db.execute(
            'SELECT payload FROM legacy_events WHERE day = ? ORDER BY seq', (date,),
        )] + [decode(row[0]) for row in self.db.execute(
            'SELECT payload FROM events WHERE day = ? ORDER BY seq', (date,),
        )]

    def dates(self):
        return [row[0] for row in self.db.execute('SELECT day FROM events UNION SELECT day FROM legacy_events ORDER BY day DESC')]

    def jobs(self):
        return [{'job_id': job, 'timestamp': stamp} for job, stamp in self.db.execute(
            'SELECT job, MIN(stamp) AS start FROM (SELECT job, stamp FROM points UNION ALL '
            'SELECT job, stamp FROM legacy_jobs) GROUP BY job ORDER BY start DESC, job',
        )]

    def track(self, job):
        if not job:
            jobs = self.jobs()
            job = jobs[0]['job_id'] if jobs else ''
        archive_size = self.db.execute(
            'SELECT SUM(length(CAST(payload AS BLOB)) + 1) FROM legacy_segments WHERE job = ?', (job,),
        ).fetchone()[0]
        self.check_size(archive_size)
        segments = [decode(row[0]) for row in self.db.execute(
            'SELECT payload FROM legacy_segments WHERE job = ? ORDER BY seq', (job,),
        )]
        previous = None
        for stamp, raw, x, y in self.db.execute(
            'SELECT stamp, attrs, x, y FROM points WHERE job = ? ORDER BY seq', (job,),
        ):
            if raw != previous:
                segments.append({'attributes': decode(raw), 'started_at': stamp, 'points': []})
                previous = raw
            segments[-1]['points'].append([x, y])
        if job and not segments and not self.db.execute('SELECT 1 FROM legacy_jobs WHERE job = ?', (job,)).fetchone():
            return {'error': 'not found'}
        return {'segments': segments, 'buffer': []}

    @staticmethod
    def check_size(size):
        if size and size > MAX_HISTORY_RESPONSE:
            raise RpcError(-32004, 'History exceeds the maximum MQTT response size',
                           {'reason_code': 'HISTORY_RESPONSE_TOO_LARGE'})

    def delete_events(self, date):
        with self.db:
            self.db.execute('BEGIN IMMEDIATE')
            selected = self.dates()
            if date is not None:
                selected = [day for day in selected if day == date]
            for table in ('events', 'legacy_events'):
                self.db.executemany(f'DELETE FROM {table} WHERE day = ?', ((day,) for day in selected))
        return {'deleted': len(selected)}

    def delete_track(self, job, current_job):
        with self.db:
            self.db.execute('BEGIN IMMEDIATE')
            outing = self.db.execute('SELECT job FROM active_outing WHERE slot = 1').fetchone()
            protected = {current_job, outing[0] if outing else ''}
            selected = [entry['job_id'] for entry in self.jobs()
                        if entry['job_id'] not in protected and (job is None or entry['job_id'] == job)]
            for table in ('points', 'legacy_segments', 'legacy_jobs'):
                self.db.executemany(f'DELETE FROM {table} WHERE job = ?', ((key,) for key in selected))
        return {'deleted': len(selected)}
