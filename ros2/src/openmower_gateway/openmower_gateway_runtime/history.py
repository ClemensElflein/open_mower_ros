"""Bounded local event and position history in the existing MQTT response shapes."""

import datetime
import hashlib
import pathlib
import sqlite3
import time
import uuid

from .wire import decode, encode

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

    def event(self, kind, attributes):
        now = time.time()
        event = {'id': uuid.uuid4().hex, 't': now, 'type': kind, **attributes}
        day = datetime.datetime.fromtimestamp(now).strftime('%Y%m%d')
        with self.db:
            self.db.execute('INSERT INTO events(day, payload) VALUES (?, ?)', (day, encode(event)))
            self._prune('events')
        return event

    def point(self, x, y, attributes):
        if attributes['job_id']:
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
        return [decode(row[0]) for row in self.db.execute(
            'SELECT payload FROM events WHERE day = ? ORDER BY seq', (date,),
        )]

    def dates(self):
        return [row[0] for row in self.db.execute('SELECT DISTINCT day FROM events ORDER BY day DESC')]

    def jobs(self):
        return [{'job_id': job, 'timestamp': stamp} for job, stamp in self.db.execute(
            'SELECT job, MIN(stamp) AS start FROM points GROUP BY job ORDER BY start DESC',
        )]

    def track(self, job):
        if not job:
            jobs = self.jobs()
            job = jobs[0]['job_id'] if jobs else ''
        segments = []
        previous = None
        for stamp, raw, x, y in self.db.execute(
            'SELECT stamp, attrs, x, y FROM points WHERE job = ? ORDER BY seq', (job,),
        ):
            if raw != previous:
                segments.append({'attributes': decode(raw), 'started_at': stamp, 'points': []})
                previous = raw
            segments[-1]['points'].append([x, y])
        if job and not segments:
            return {'error': 'not found'}
        return {'segments': segments, 'buffer': []}

    def delete_events(self, date):
        with self.db:
            if date is None:
                rows = self.db.execute('SELECT COUNT(DISTINCT day) FROM events').fetchone()[0]
                self.db.execute('DELETE FROM events')
            else:
                rows = int(self.db.execute('DELETE FROM events WHERE day = ?', (date,)).rowcount > 0)
        return {'deleted': rows}

    def delete_track(self, job, current_job):
        with self.db:
            if job is None:
                rows = self.db.execute('SELECT COUNT(DISTINCT job) FROM points WHERE job != ?',
                                       (current_job,)).fetchone()[0]
                self.db.execute('DELETE FROM points WHERE job != ?', (current_job,))
            elif job != current_job:
                rows = int(self.db.execute('DELETE FROM points WHERE job = ?', (job,)).rowcount > 0)
            else:
                rows = 0
        return {'deleted': rows}
