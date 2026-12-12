"""Allowlisted FULL reports. The receiver uses the same strict validator."""

import math
import re
import secrets

from .catalog import FAULTS
from .local import json_bytes, parse_json

#: Maximum serialized size of a FULL report accepted for storage or decoding.
MAX_REPORT_BYTES = 480 * 1024
#: Combined point budget for boundaries, holes and planned paths.
MAX_POINTS = 10000
#: Longest permitted elapsed time in seconds for a trace sample or event.
MAX_RUN_SECONDS = 12 * 60 * 60
#: Maximum number of state, blade and fault events in one report.
MAX_EVENTS = 512
#: Mission state labels permitted in structured telemetry events.
MISSION_STATES = frozenset({
    'Ready', 'Docked', 'Recording', 'Undocking', 'Acquire', 'Planning', 'Transit', 'SpinUp', 'Cutting',
    'Transfer', 'NavigationTest', 'RecoveryBackup', 'RecoveryForward', 'DockTransit', 'DockApproach', 'DockSettle', 'DockReacquire', 'Paused', 'Emergency',
})
#: Fault codes eligible for export after checking membership in the fault catalog.
LOG_CODES = frozenset({
    'V1_MAINBOARD_STALE', 'HARDWARE_EMERGENCY', 'HARDWARE_STATUS_STALE', 'XBOT_PEER_UNAVAILABLE',
    'BLADE_CONFIRMATION_LOST', 'BLADE_SPINUP_TIMEOUT', 'NTRIP_CORRECTIONS_UNAVAILABLE', 'POSITION_UNAVAILABLE',
    'HEADING_UNCONFIRMED', 'BATTERY_LOW', 'MOTOR_HOT', 'RAIN_HOLD', 'DOCK_CHARGING_UNCONFIRMED',
    'DOCK_FAILED', 'MAP_REVISION_CHANGED', 'NAVIGATION_FAILED', 'STORAGE_EXHAUSTED', 'COMPONENT_ERROR',
})
#: Geometry classes that may appear in an exported map.
AREA_KINDS = frozenset({'mow', 'navigation', 'obstacle'})
#: Allowed labels for planned paths in a FULL report.
SEGMENT_KINDS = frozenset({'cut', 'transit'})


def object_fields(value, fields):
    """Require exactly the named fields to prevent extra data entering a report."""
    if not isinstance(value, dict) or set(value) != set(fields.split()):
        raise ValueError('Unexpected report fields')
    return value


def number(value, limit=1e8):
    """Check a finite numeric value against a symmetric bound, excluding booleans."""
    if type(value) not in (int, float) or not -limit <= value <= limit:
        raise ValueError('Invalid report number')
    return value


def enum(value, choices):
    """Require a string from the provided set of report codes."""
    if not isinstance(value, str) or value not in choices:
        raise ValueError('Invalid report code')
    return value


def sequence(value, max_length, min_length=0):
    """Check a JSON array against inclusive length bounds."""
    if not isinstance(value, list) or not min_length <= len(value) <= max_length:
        raise ValueError('Invalid report sequence length')
    return value


def vector(value, limit=1e8):
    """Return a two-component vector with each coordinate in range."""
    return [number(coord, limit) for coord in sequence(value, 2, 2)]


def validate_report(value, *, preview=False):
    """Check the FULL schema, allowing absent plan and trace samples in a local preview."""
    object_fields(value, 'schema level report_id map plan trace events')
    if type(value['schema']) is not int or value['schema'] != 1 or value['level'] != 'FULL':
        raise ValueError('Unrecognized report version')
    if not isinstance(value['report_id'], str) or re.fullmatch(r'[0-9a-f]{32}', value['report_id']) is None:
        raise ValueError('Invalid report identifier')
    area_map = object_fields(value['map'], 'areas docks')
    points = 0

    def ring(coords, minimum):
        """Validate one ring or path and charge it against the shared geometry budget."""
        nonlocal points
        points += len(sequence(coords, MAX_POINTS, minimum))
        if points > MAX_POINTS:
            raise ValueError('Report geometry limit exceeded')
        for xy in coords:
            vector(xy)

    for area in sequence(area_map['areas'], 128, 1):
        object_fields(area, 'kind boundary holes')
        enum(area['kind'], AREA_KINDS)
        ring(area['boundary'], 3)
        for hole in sequence(area['holes'], 512):
            ring(hole, 3)
    for dock in sequence(area_map['docks'], 32):
        object_fields(dock, 'point heading')
        vector(dock['point'])
        number(dock['heading'], 3.142)
    for segment in sequence(value['plan'], 1024, 0 if preview else 1):
        object_fields(segment, 'kind points')
        enum(segment['kind'], SEGMENT_KINDS)
        ring(segment['points'], 2)

    def verify_times(records):
        """Require nonnegative, nondecreasing elapsed times within the run limit."""
        previous = -1
        for record in records:
            elapsed = number(record['elapsed_s'], MAX_RUN_SECONDS)
            if elapsed < previous or elapsed < 0:
                raise ValueError('Invalid report elapsed time')
            previous = elapsed

    trace = sequence(value['trace'], 8000, 0 if preview else 2)
    for point in trace:
        object_fields(point, 'point heading velocity elapsed_s')
        vector(point['point'])
        number(point['heading'], 3.142)
        if point['velocity'] is not None:
            vector(point['velocity'], 5)
    verify_times(trace)

    for event in sequence(value['events'], MAX_EVENTS):
        if not isinstance(event, dict):
            raise ValueError('Invalid report event')
        event_type = enum(event.get('type'), {'state', 'blade', 'fault'})
        if event_type == 'state':
            object_fields(event, 'type elapsed_s state')
            enum(event['state'], MISSION_STATES)
        elif event_type == 'blade':
            object_fields(event, 'type elapsed_s state')
            enum(event['state'], {'measured_stationary', 'measured_moving', 'unconfirmed'})
        else:
            object_fields(event, 'type elapsed_s code')
            enum(event['code'], LOG_CODES & FAULTS.keys())
    verify_times(value['events'])
    return value


def decode_report(raw):
    """Enforce the wire size limit before parsing and validating a FULL report."""
    if len(raw) > MAX_REPORT_BYTES:
        raise ValueError('Report exceeds byte limit')
    return validate_report(parse_json(raw))


def _map_geometry(document):
    """Extract allowed area and dock geometry without map names or identifiers."""
    kinds = {'mow': 'mow', 'nav': 'navigation', 'obstacle': 'obstacle'}
    areas = []
    for area in sequence(document['areas'], 128):
        kind = kinds.get(area.get('properties', {}).get('type'))
        if kind is not None:
            areas.append({'kind': kind,
                          'boundary': [_xy(p) for p in sequence(area['outline'], MAX_POINTS, 3)],
                          'holes': [[_xy(p) for p in sequence(hole, MAX_POINTS, 3)]
                                    for hole in sequence(area.get('holes', []), 512)]})
    if not areas:
        raise ValueError('No saved mowing geometry is available')
    docks = [{'point': _xy(dock['position']), 'heading': number(dock['heading'])}
             for dock in sequence(document['docking_stations'], 32)]
    return areas, docks


def _xy(p):
    """Read a pair of bounded map coordinates from a stored point."""
    return [number(p['x']), number(p['y'])]


def make_report(document, plan, trace, events, start, *, preview=False):
    """Build a validated report with elapsed times and a randomized local coordinate frame."""
    areas, docks = _map_geometry(document)
    ox, oy = areas[0]['boundary'][0]
    random = secrets.SystemRandom()
    angle = random.uniform(-math.pi, math.pi)
    c, s = math.cos(angle), math.sin(angle)
    tx, ty = random.uniform(-256, 256), random.uniform(-256, 256)

    def point(p):
        """Translate and rotate a position into the shared report frame."""
        x, y = vector(p)
        dx, dy = x - ox, y - oy
        return [round(c * dx - s * dy + tx, 3), round(s * dx + c * dy + ty, 3)]

    def heading(value):
        """Apply the report rotation and wrap the resulting heading in radians."""
        return round(math.remainder(number(value) + angle, math.tau), 4)

    def velocity(v):
        """Rotate velocity without translation, preserving missing observations."""
        if v is None:
            return None
        x, y = vector(v, 5)
        return [round(c*x - s*y, 3), round(s*x + c*y, 3)]

    def elapsed(stamp):
        """Return seconds since run start rounded to tenths."""
        return round(number(stamp - start, MAX_RUN_SECONDS), 1)

    sanitized = {'schema': 1, 'level': 'FULL', 'report_id': secrets.token_hex(16),
                 'map': {'areas': [{'kind': area['kind'], 'boundary': [point(p) for p in area['boundary']],
                                    'holes': [[point(p) for p in hole] for hole in area['holes']]}
                                   for area in areas],
                         'docks': [{'point': point(dock['point']), 'heading': heading(dock['heading'])}
                                   for dock in docks]},
                 'plan': [{'kind': enum(edge['kind'], SEGMENT_KINDS),
                           'points': [point(p) for p in sequence(edge['points'], MAX_POINTS, 2)]}
                          for edge in sequence(plan, 1024)],
                 'trace': [{'point': point(sample['point']), 'heading': heading(sample['heading']),
                            'velocity': velocity(sample.get('velocity')), 'elapsed_s': elapsed(sample['at'])}
                           for sample in sequence(trace, 8000)],
                 'events': []}
    for event in sequence(events, MAX_EVENTS):
        kind = event.get('type')
        record = {'type': kind, 'elapsed_s': elapsed(event['at'])}
        if kind in ('state', 'blade'):
            record['state'] = event['state']
        elif kind == 'fault' and event.get('code') in LOG_CODES:
            record['code'] = event['code']
        else:
            continue
        sanitized['events'].append(record)
    validate_report(sanitized, preview=preview)
    if len(json_bytes(sanitized)) > MAX_REPORT_BYTES:
        raise ValueError('Report exceeds byte limit')
    return sanitized
