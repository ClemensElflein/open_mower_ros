"""The existing app formats at the integration boundary."""

import json
import struct
from dataclasses import dataclass

#: Byte limit for ordinary MQTT RPC requests and responses.
MAX_PACKET = 1024 * 1024
#: Larger byte budget for bounded event and position history responses.
MAX_HISTORY_RESPONSE = 8 * MAX_PACKET
#: Maximum BSON size in bytes for two joystick axes encoded as doubles.
TELEOP_MAX_PACKET = 29


class RpcError(Exception):
    """JSON-RPC failure with a numeric code and optional structured details."""

    def __init__(self, code, message, data=None):
        """Preserve the response code, human-readable message and optional error data."""
        super().__init__(message)
        self.code = code
        self.data = data


def encode(value):
    """Produce compact JSON while rejecting nonfinite numbers."""
    return json.dumps(value, ensure_ascii=False, allow_nan=False, separators=(',', ':'))


def _unique_pairs(pairs):
    """Build a JSON object and reject conflicting or repeated keys."""
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f'Duplicate JSON key {key!r}')
        result[key] = value
    return result


def _reject_constant(value):
    """Reject nonstandard JSON NaN and infinity literals."""
    raise ValueError(f'Invalid JSON constant {value}')


def decode(payload):
    """Parse JSON while rejecting duplicate keys and nonstandard numeric constants."""
    return json.loads(payload, object_pairs_hook=_unique_pairs, parse_constant=_reject_constant)


def parse_rpc(payload):
    """Require a JSON object with a bounded UTF-8 request ID for response correlation."""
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


def parse_teleop(payload):
    """Read the web app's BSON document with two bounded joystick axes."""
    if not 21 <= len(payload) <= TELEOP_MAX_PACKET:
        raise ValueError('Invalid joystick document size')
    if struct.unpack_from('<i', payload)[0] != len(payload) or payload[-1] != 0:
        raise ValueError('Invalid joystick document')
    values = {}
    offset = 4
    while offset < len(payload) - 1:
        key = payload[offset + 1:offset + 3]
        if key not in (b'vx', b'vz') or key in values or payload[offset + 3:offset + 4] != b'\x00':
            raise ValueError('Invalid joystick axis')
        layout = {0x01: '<d', 0x10: '<i'}.get(payload[offset])
        offset += 4
        if layout is None or offset + struct.calcsize(layout) >= len(payload):
            raise ValueError('Invalid joystick axis encoding')
        value = struct.unpack_from(layout, payload, offset)[0]
        if not -1 <= value <= 1:
            raise ValueError('Joystick axis is outside its permitted range')
        values[key] = value
        offset += struct.calcsize(layout)
    if len(values) != 2:
        raise ValueError('Missing joystick axis')
    return values[b'vx'], values[b'vz']


@dataclass(frozen=True)
class Action:
    """Map an application action suffix and display label to a mission command."""

    suffix: str
    label: str
    command: str
    argument: str = ''

    @property
    def id(self):
        """Return the full action identifier used by Home Assistant."""
        return 'mower_logic' + self.suffix


#: Ordered actions exposed through the Home Assistant OpenMower integration.
HA_ACTIONS = (
    Action(':idle/start_mowing', 'Start mowing', 'StartMowing'),
    Action(':idle/start_area_recording', 'Start area recording', 'StartRecording', 'paused'),
    Action(':mowing/pause', 'Pause mowing', 'Pause'),
    Action(':mowing/continue', 'Continue mowing', 'Resume'),
    Action(':mowing/abort_mowing', 'Return to dock', 'Dock'),
    Action(':mowing/skip_area', 'Skip area', 'SkipArea'),
    Action(':mowing/skip_path', 'Skip path', 'SkipSegment'),
    Action(':docking/abort_docking', 'Pause docking', 'Pause'),
    Action('/reset_emergency', 'Reset emergency', 'AcknowledgeEmergency'),
    Action(':area_recording/start_recording', 'Start recording', 'BeginPolygon'),
    Action(':area_recording/stop_recording', 'Stop recording', 'FinishPolygon'),
    Action(':area_recording/finish_navigation_area', 'Save navigation area', 'SaveRecording', 'navigation_keep'),
    Action(':area_recording/finish_mowing_area', 'Save mowing area', 'SaveRecording', 'mow_keep'),
    Action(':area_recording/exit_recording_mode', 'Exit recording mode', 'DiscardRecording'),
    Action(':area_recording/finish_discard', 'Discard recording', 'DiscardRecordingDraft'),
    Action(':area_recording/record_dock', 'Record dock', 'RecordDock', 'sample'),
    Action(':area_recording/auto_point_collecting_enable', 'Enable automatic point collection', 'EnableAutomaticCollection'),
    Action(':area_recording/auto_point_collecting_disable', 'Disable automatic point collection', 'DisableAutomaticCollection'),
    Action(':area_recording/collect_point', 'Collect point', 'SampleRecording'),
    Action(':area_recording/start_manual_mowing', 'Start manual mowing', 'StartManualMowing'),
    Action(':area_recording/stop_manual_mowing', 'Stop manual mowing', 'StopManualMowing'),
)
#: Lookup for translating incoming Home Assistant action IDs to mission commands.
HA_ACTION_BY_ID = {action.id: action for action in HA_ACTIONS}

#: Mission state names grouped into the app's display states.
APP_STATE = {
    'Ready': 'IDLE', 'Docked': 'IDLE', 'Recording': 'AREA_RECORDING',
    'Undocking': 'UNDOCKING', 'Acquire': 'MOWING', 'Planning': 'MOWING',
    'Transit': 'MOWING', 'RecoveryBackup': 'MOWING', 'RecoveryForward': 'MOWING', 'SpinUp': 'MOWING', 'Cutting': 'MOWING', 'Transfer': 'MOWING',
    'NavigationTest': 'NAVIGATION_TEST', 'DockTransit': 'DOCKING', 'DockApproach': 'DOCKING',
    'DockSettle': 'DOCKING', 'DockReacquire': 'DOCKING', 'Paused': 'PAUSED',
    'Emergency': 'EMERGENCY',
}


def app_state(mission):
    """Project a mission snapshot to the app state, distinguishing blade-off tests."""
    if mission is None:
        return 'UNKNOWN'
    state = APP_STATE.get(mission.state, mission.state)
    if mission.blade_off_test and state == 'MOWING':
        return 'NAVIGATION_TEST'
    return state


def ha_action_enabled(action, mission):
    """Check both mission permission and whether the action fits the current app state."""
    if mission is None or action.command not in mission.allowed_commands:
        return False
    if action.suffix.startswith(':idle/'):
        return mission.state in ('Ready', 'Docked')
    if action.suffix.startswith(':mowing/'):
        if action.command == 'Dock':
            return mission.state != 'Recording'
        if action.command == 'Resume':
            return mission.state == 'Paused'
        if action.command == 'Pause':
            return APP_STATE.get(mission.state) in ('MOWING', 'NAVIGATION_TEST', 'DOCKING', 'UNDOCKING')
        return APP_STATE.get(mission.state) in ('MOWING', 'NAVIGATION_TEST')
    if action.suffix.startswith(':docking/'):
        return APP_STATE.get(mission.state) == 'DOCKING'
    return True
