"""A bounded live capture of a newly observed mowing run."""

import hashlib
import json
import time

from .full import LOG_CODES, MAX_EVENTS, MAX_POINTS, MAX_RUN_SECONDS, MISSION_STATES, make_report
from .local import parse_json, read_limited

#: Mission states in which a newly observed job may start a FULL capture.
START_STATES = {'Undocking', 'Acquire', 'Planning'}
#: Mission states that close the current run even if its job ID is unchanged.
END_STATES = {'Docked', 'Ready', 'Emergency'}
#: Local data, format and storage failures that can interrupt optional capture.
COLLECTION_ERRORS = (OSError, ValueError, TypeError, KeyError, AttributeError, RecursionError)
#: Detailed local causes exported under the common HEADING_UNCONFIRMED code.
LOCAL_HEADING_CODES = frozenset({
    'HEADING_MOTION_STALE', 'HEADING_MOTION_UNAVAILABLE', 'HEADING_MOTION_DISAGREEMENT',
    'HEADING_CONFIDENCE_EXHAUSTED',
})


class RunCapture:
    """Collect bounded plan, path and event data for a job that starts after consent."""

    def __init__(self, path, *, clock=time.monotonic):
        """Set up an idle capture with a map source and a clock for relative timestamps."""
        self.map_path = path
        self.clock = clock
        self.last_job = None
        self.job = None
        self.start = None
        self.document = None
        self.revision = None
        self.plans = {}
        self.points = 0
        self.trace = []
        self.events = []
        self.last_motion = None
        self.last_state = None
        self.last_blade = None
        self.last_faults = set()

    def mission(self, job, state, blade_off_test):
        """Track job boundaries and state transitions and return any completed report."""
        if self.last_job is None:
            # The first snapshot may be transient-local from before consent.
            self.last_job = job
        if self.job is not None and (self.job != job or state in END_STATES):
            report = self._finish()
        else:
            report = None
        if not blade_off_test and job and job != self.last_job and state in START_STATES:
            self._start(job)
        self.last_job = job
        if self.job and state in MISSION_STATES and self.last_state != state:
            self._event('state', state=state)
            self.last_state = state
        return report

    def _start(self, job):
        """Snapshot the map and its revision before collecting samples for a new job."""
        try:
            document = parse_json(read_limited(self.map_path, 4 * 1024 * 1024))
            canonical = json.dumps(document, ensure_ascii=False, allow_nan=False, sort_keys=True, separators=(',', ':'))
            self.revision = hashlib.sha256(canonical.encode()).hexdigest()
        except COLLECTION_ERRORS:
            return
        self.job = job
        self.start = self.clock()
        self.document = document
        self.plans = {}
        self.points = 0
        self.trace = []
        self.events = []
        self.last_state = None
        self.last_blade = None
        self.last_faults = set()

    def _finish(self):
        """Build a report only with a plan and trace and always release the raw run data."""
        self.job = None
        try:
            if len(self.trace) >= 2 and self.plans:
                plan = [segment for segments in self.plans.values() for segment in segments]
                return make_report(self.document, plan, self.trace, self.events, self.start)
        except COLLECTION_ERRORS:
            pass
        finally:
            self.document = None
            self.plans.clear()
            self.trace.clear()
            self.events.clear()
        return None

    def plan(self, message):
        """Retain each matching plan once, invalidating a run that exceeds its point budget."""
        if self.job is None or len(message) > 1024 * 1024:
            return
        try:
            payload = parse_json(message)
            if payload['job_id'] != self.job or payload['map_revision'] != self.revision:
                return
            segments = payload['segments']
            plan_id = payload['plan_id']
            if not isinstance(plan_id, str) or not plan_id or not isinstance(segments, list) or not segments:
                return
            if plan_id in self.plans:
                return
            count = sum(len(segment['points']) for segment in segments)
            if self.points + count > MAX_POINTS or len(self.plans) >= 128:
                self._invalidate()
                return
            self.plans[plan_id] = segments
            self.points += count
        except COLLECTION_ERRORS:
            return

    def _invalidate(self):
        """Discard an incomplete or oversized run without producing a report."""
        self.job = None
        self.document = None
        self.plans.clear()
        self.trace.clear()
        self.events.clear()

    def pose(self, x, y, yaw, velocity):
        """Sample map position, yaw and optional velocity at most twice per second."""
        if self.job is not None:
            now = self.clock()
            if now - self.start > MAX_RUN_SECONDS or len(self.trace) >= 8000:
                self._invalidate()
            elif not self.trace or now - self.trace[-1]['at'] >= 0.5:
                self.trace.append({'point': [x, y], 'heading': yaw, 'velocity': velocity, 'at': now})

    def _event(self, event_type, **kwargs):
        """Append a timestamped event while the run is active and within its event budget."""
        if self.job is not None and len(self.events) < MAX_EVENTS:
            self.events.append({'type': event_type, 'at': self.clock(), **kwargs})

    def blade(self, valid, rpm):
        """Record transitions between measured motion, standstill and unknown feedback."""
        if self.job is not None:
            state = ('measured_moving' if abs(rpm) >= 1.0 else 'measured_stationary') if valid else 'unconfirmed'
            if state != self.last_blade:
                self._event('blade', state=state)
                self.last_blade = state

    def faults(self, codes):
        """Add newly observed reportable faults after grouping local heading failures."""
        if self.job is not None:
            allowed = LOG_CODES.intersection('HEADING_UNCONFIRMED' if code in LOCAL_HEADING_CODES else code
                                             for code in codes)
            for code in sorted(allowed - self.last_faults):
                self._event('fault', code=code)
            self.last_faults = allowed
