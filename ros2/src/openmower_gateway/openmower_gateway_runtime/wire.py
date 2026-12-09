"""The existing app formats at the integration boundary."""

import json
import math
import struct
from dataclasses import dataclass

MAX_PACKET = 1024 * 1024
MAX_HISTORY_RESPONSE = 8 * MAX_PACKET


class RpcError(Exception):
    def __init__(self, code, message, data=None):
        super().__init__(message)
        self.code = code
        self.data = data


def encode(value):
    return json.dumps(value, ensure_ascii=False, allow_nan=False, separators=(',', ':'))


def _unique_pairs(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f'Duplicate JSON key {key!r}')
        result[key] = value
    return result


def _reject_constant(value):
    raise ValueError(f'Invalid JSON constant {value}')


def decode(payload):
    return json.loads(payload, object_pairs_hook=_unique_pairs, parse_constant=_reject_constant)


def parse_rpc(payload):
    try:
        request = decode(payload)
    except (ValueError, RecursionError):
        raise RpcError(-32700, 'Could not parse request JSON') from None
    if not isinstance(request, dict):
        raise RpcError(-32600, 'Request is not a JSON object')
    request_id = request.get('id')
    if not isinstance(request_id, str) or not 1 <= len(request_id) <= 128:
        raise RpcError(-32600, 'ID must be a nonempty string of up to 128 characters')
    try:
        request_id.encode()
    except UnicodeError:
        raise RpcError(-32600, 'Invalid request ID encoding') from None
    return request


def cstring(value):
    return value.encode().replace(b'\x00', b'') + b'\x00'


def legacy_flag_rows(rows, *flags):
    """The ROS 1 bridge encoded these ROS bool fields as BSON integers."""
    return [{**row, **{name: int(row[name]) for name in flags}} for row in rows]


def legacy_float_fields(record, *fields):
    """Dart's native BSON decoder distinguishes doubles from integers."""
    return {**record, **{name: float(record[name]) for name in fields
                        if type(record.get(name)) in (int, float)}}


def legacy_polygon_points(points):
    if not isinstance(points, list):
        return points
    return [legacy_float_fields(point, 'x', 'y') if isinstance(point, dict) else point
            for point in points]


def legacy_bson_map(document):
    """Convert only geometry fields read as doubles by classic clients."""
    result = {
        **document,
        'areas': [{**area, 'outline': legacy_polygon_points(area['outline'])}
                  for area in document['areas']],
        'docking_stations': [
            {**legacy_float_fields(dock, 'heading'),
             'position': legacy_float_fields(dock['position'], 'x', 'y')}
            for dock in document['docking_stations']
        ],
        'docking_pose': legacy_float_fields(document['docking_pose'], 'x', 'y', 'heading'),
        'meta': legacy_float_fields(document['meta'], 'mapCenterX', 'mapCenterY', 'mapWidth', 'mapHeight'),
    }
    for key in ('working_areas', 'navigation_areas'):
        result[key] = [
            {**area, 'outline': legacy_polygon_points(area['outline']),
             'obstacles': [legacy_polygon_points(hole) for hole in area['obstacles'] or []]}
            for area in document[key]
        ]
    return result


def bson(document):
    """Encode the JSON value types used in legacy messages."""
    fields = bytearray()
    for key, value in document.items():
        name = cstring(key)
        if value is None:
            code, data = 0x0A, b''
        elif isinstance(value, bool):
            code, data = 0x08, bytes((value,))
        elif isinstance(value, int):
            if -(2**31) <= value < 2**31:
                code, data = 0x10, struct.pack('<i', value)
            elif -(2**63) <= value < 2**63:
                code, data = 0x12, struct.pack('<q', value)
            else:
                code, data = 0x01, struct.pack('<d', float(value))
        elif isinstance(value, float):
            code, data = 0x01, struct.pack('<d', value)
        elif isinstance(value, str):
            raw = value.encode() + b'\x00'
            code, data = 0x02, struct.pack('<i', len(raw)) + raw
        elif isinstance(value, dict):
            code, data = 0x03, bson(value)
        elif isinstance(value, list):
            code, data = 0x04, bson({str(index): item for index, item in enumerate(value)})
        else:
            raise ValueError('Unsupported BSON value')
        fields.extend(bytes((code,)) + name + data)
    return struct.pack('<i', len(fields) + 5) + fields + b'\x00'


def teleop(payload):
    """Read the legacy BSON document containing two numeric velocity axes."""
    if not isinstance(payload, bytes) or not 5 <= len(payload) <= 64:
        raise ValueError('invalid teleop packet size')
    if struct.unpack_from('<i', payload)[0] != len(payload) or payload[-1] != 0:
        raise ValueError('invalid BSON teleop document')
    values = {}
    offset = 4
    while offset < len(payload) - 1:
        kind = payload[offset]
        key = payload[offset + 1:offset + 3]
        if key not in (b'vx', b'vz') or key in values or payload[offset + 3:offset + 4] != b'\x00':
            raise ValueError('invalid BSON teleop field')
        fmt = {0x01: '<d', 0x10: '<i', 0x12: '<q'}.get(kind)
        if fmt is None:
            raise ValueError('invalid BSON teleop value')
        offset += 4
        size = struct.calcsize(fmt)
        if offset + size >= len(payload):
            raise ValueError('truncated BSON teleop value')
        values[key] = struct.unpack_from(fmt, payload, offset)[0]
        offset += size
    if set(values) != {b'vx', b'vz'} or not all(math.isfinite(v) for v in values.values()):
        raise ValueError('nonfinite or missing teleop axes')
    return values[b'vx'], values[b'vz']


@dataclass(frozen=True)
class Action:
    suffix: str
    label: str
    command: str | None = None
    argument: str = ''

    @property
    def id(self):
        return 'mower_logic' + self.suffix


ACTIONS = (
    Action(':idle/start_mowing', 'Start mowing', 'StartMowing'),
    Action(':idle/start_area_recording', 'Start area recording', 'StartRecording', 'legacy'),
    Action(':idle/start_navigation_test', 'Run blade-off navigation test', 'StartNavigationTest'),
    Action(':idle/reset_job', 'Reset mowing job', 'DiscardJob'),
    Action(':mowing/pause', 'Pause mowing', 'Pause'),
    Action(':mowing/continue', 'Continue mowing', 'Resume'),
    Action(':mowing/abort_mowing', 'Return to dock', 'Dock'),
    Action(':mowing/skip_area', 'Skip area', 'SkipArea'),
    Action(':mowing/skip_path', 'Skip path', 'SkipSegment'),
    Action(':undocking/abort_undocking', 'Pause undocking', 'Pause'),
    Action(':docking/abort_docking', 'Pause docking', 'Pause'),
    Action('/reset_emergency', 'Reset emergency', 'AcknowledgeEmergency'),
    Action(':area_recording/start_recording', 'Start recording', 'BeginPolygon'),
    Action(':area_recording/stop_recording', 'Stop recording', 'FinishPolygon'),
    Action(':area_recording/finish_navigation_area', 'Save navigation area', 'SaveRecording', 'navigation_keep'),
    Action(':area_recording/finish_mowing_area', 'Save mowing area', 'SaveRecording', 'mow_keep'),
    Action(':area_recording/exit_recording_mode', 'Exit recording mode', 'DiscardRecording'),
    Action(':area_recording/finish_discard', 'Discard recording', 'DiscardRecordingDraft'),
    Action(':area_recording/record_dock', 'Record dock', 'RecordDock', 'legacy'),
    Action(':area_recording/auto_point_collecting_enable', 'Enable automatic point collection', 'EnableAutomaticCollection'),
    Action(':area_recording/auto_point_collecting_disable', 'Disable automatic point collection', 'DisableAutomaticCollection'),
    Action(':area_recording/collect_point', 'Collect point', 'SampleRecording'),
    Action(':area_recording/start_manual_mowing', 'Start manual mowing', 'StartManualMowing'),
    Action(':area_recording/stop_manual_mowing', 'Stop manual mowing', 'StopManualMowing'),
)
ACTION_BY_ID = {action.id: action for action in ACTIONS}

LEGACY_STATE = {
    'Ready': 'IDLE', 'Docked': 'IDLE', 'Recording': 'AREA_RECORDING',
    'Undocking': 'UNDOCKING', 'Acquire': 'MOWING', 'Planning': 'MOWING',
    'Transit': 'MOWING', 'RecoveryBackup': 'MOWING', 'RecoveryForward': 'MOWING', 'SpinUp': 'MOWING', 'Cutting': 'MOWING', 'Transfer': 'MOWING',
    'NavigationTest': 'NAVIGATION_TEST', 'DockTransit': 'DOCKING', 'DockApproach': 'DOCKING',
    'DockSettle': 'DOCKING', 'DockReacquire': 'DOCKING', 'Paused': 'PAUSED',
    'Emergency': 'EMERGENCY',
}


def legacy_state(mission):
    if mission is None:
        return 'UNKNOWN'
    state = LEGACY_STATE.get(mission.state, mission.state)
    if mission.blade_off_test and state == 'MOWING':
        return 'NAVIGATION_TEST'
    return state


def action_enabled(action, mission):
    if mission is None or action.command not in mission.allowed_commands:
        return False
    if action.suffix.startswith(':idle/'):
        return mission.state in ('Ready', 'Docked')
    if action.suffix.startswith(':mowing/'):
        if action.command == 'Dock':
            return mission.state != 'Recording'
        if action.command == 'Resume':
            return mission.state == 'Paused'
        return LEGACY_STATE.get(mission.state) in ('MOWING', 'NAVIGATION_TEST')
    if action.suffix.startswith(':docking/'):
        return LEGACY_STATE.get(mission.state) == 'DOCKING'
    if action.suffix.startswith(':undocking/'):
        return mission.state == 'Undocking'
    return True


def legacy_map(document):
    # Older app builds use the map center for their initial viewport.
    points = [point for area in document['areas'] for point in area['outline']]
    xs = [point['x'] for point in points] or [0]
    ys = [point['y'] for point in points] or [0]
    dock_id = document.get('selected_dock_id')
    docks = document['docking_stations']
    dock = next((dock for dock in docks if dock['id'] == dock_id), docks[0] if docks else None)
    return {
        **document,
        'meta': {
            'mapCenterX': (min(xs) + max(xs)) / 2, 'mapCenterY': (min(ys) + max(ys)) / 2,
            'mapWidth': max(xs) - min(xs), 'mapHeight': max(ys) - min(ys),
        },
        'docking_pose': {**dock['position'], 'heading': dock['heading']} if dock else
                        {'x': 0, 'y': 0, 'heading': None},
        'working_areas': [{'name': area.get('properties', {}).get('name', ''),
                           'outline': area['outline'], 'obstacles': area.get('holes', [])}
                          for area in document['areas'] if area.get('properties', {}).get('type') == 'mow'],
        'navigation_areas': [{'name': area.get('properties', {}).get('name', ''),
                              'outline': area['outline'], 'obstacles': area.get('holes', [])}
                             for area in document['areas'] if area.get('properties', {}).get('type') == 'nav'],
    }
