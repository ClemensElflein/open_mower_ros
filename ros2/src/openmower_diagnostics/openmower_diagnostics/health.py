"""Assemble operator status from typed, freshness-checked local observations."""

from dataclasses import asdict
import errno
import hashlib
import json
import os
from pathlib import Path
import stat
import subprocess
import time

from .catalog import CATALOG_VERSION, FAULTS, WAITING_CODES
from .local import parse_json, read_config, read_limited
from .full import MISSION_STATES

#: Observation sources recognized by the local status snapshot.
STATUSES = ('hardware', 'localization', 'mission', 'ntrip', 'gateway')
#: Maximum age in seconds for a ROS observation to contribute to live status.
MAX_AGE = 5
#: Freshness limit in seconds for V1 bridge and V2 sound status files.
NATIVE_MAX_AGE = 16
#: Mission state labels accepted in local and support summaries.
KNOWN_STATES = MISSION_STATES
#: Fixed text for navigation readiness tokens, omitting configured ROS names.
NAVIGATION_OBSERVATIONS = {
    'service_discovery': 'Waiting to discover the Nav2 lifecycle readiness service',
    'first_reply_pending': 'Waiting for the first Nav2 lifecycle readiness reply',
    'request_timeout': 'The Nav2 lifecycle readiness request timed out',
    'inactive_reply': 'The Nav2 lifecycle manager reported inactive managed nodes',
    'active_reply_expired': 'The last active Nav2 lifecycle readiness reply expired',
}
#: Numeric and boolean bridge observations allowed in the local health report.
NATIVE_FIELDS = {'board_ready', 'esc_feedback_ready', 'board_errno', 'left_errno', 'right_errno', 'blade_errno',
                 'board_frames_rejected', 'esc_frames_rejected', 'commissioned', 'config_readback_length',
                 'config_mismatch'}
#: Recognized correction-stream states and failure codes.
NTRIP_CODES = {
    'CONNECTING', 'TCP_CONNECTED', 'TLS_ESTABLISHED', 'REQUEST_SENT', 'SESSION_ACCEPTED', 'STREAM_ACTIVE',
    'STREAM_RECOVERED', 'AUTH_FAILED', 'ACCESS_FORBIDDEN', 'MOUNTPOINT_INVALID', 'RATE_LIMITED',
    'SERVICE_UNAVAILABLE', 'UPSTREAM_ERROR', 'DNS_FAILED', 'CONNECT_FAILED', 'REQUEST_FAILED',
    'TRANSPORT_HEADER_FAILED', 'PROTOCOL_ERROR', 'TLS_ERROR', 'SESSION_START_TIMEOUT', 'RTCM_TIMEOUT',
    'STREAM_CLOSED', 'SESSION_EMPTY', 'SESSION_NO_VALID_RTCM', 'BACKOFF', 'READ_FAILED', 'STOPPED_MAX_ATTEMPTS',
    'RTCM_CRC_ERROR', 'RTCM_BUFFER_TRIMMED',
}


def safe_code(code):
    """Preserve known status codes and map unrecognized text to a generic fault."""
    if not isinstance(code, str) or not code:
        return ''
    return code if code in FAULTS or code in WAITING_CODES else 'COMPONENT_ERROR'


def navigation_observation(detail):
    """Extract a recognized Nav2 status token from the end of mission detail."""
    _, marker, suffix = detail.rpartition(' [nav2:')
    if marker and suffix.endswith(']') and (token := suffix[:-1]) in NAVIGATION_OBSERVATIONS:
        return token
    return None


def _journal():
    """Return bounded recent V1 journal lines, tolerating an unavailable journal."""
    try:
        result = subprocess.run(
            ['journalctl', '--no-pager', '-o', 'cat', '-n', '32', '--since=-3min',
             '-t', 'openmower-v1-bridge', '+', '_SYSTEMD_UNIT=openmower-v1-bridge.service'],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, timeout=1, check=False,
        )
        return result.stdout[-65536:].splitlines()
    except (OSError, subprocess.TimeoutExpired):
        return []


def _tail(path):
    """Read the last 32 KiB of a regular health log, returning no lines on failure."""
    try:
        with os.fdopen(os.open(path, os.O_RDONLY | os.O_NONBLOCK), 'rb') as stream:
            if not stat.S_ISREG(os.fstat(stream.fileno()).st_mode):
                return []
            stream.seek(max(0, os.fstat(stream.fileno()).st_size - 32768))
            return stream.read(32768).splitlines()
    except OSError:
        return []


def native_service_state():
    """Report a recognized systemd state for the V1 bridge or mark it unavailable."""
    try:
        process = subprocess.run(
            ['systemctl', 'show', '-p', 'ActiveState', '--value', '--', 'openmower-v1-bridge.service'],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, timeout=1, check=False,
        )
        value = process.stdout.decode('ascii', errors='ignore').strip()
        return value if process.returncode == 0 and value in {
            'active', 'inactive', 'activating', 'deactivating', 'failed', 'reloading'
        } else 'unavailable'
    except (OSError, subprocess.TimeoutExpired):
        return 'unavailable'


def native_health(data_dir, include_journal=False):
    """Select the newest valid bridge observation from local output and optional journal."""
    lines = _tail(Path(data_dir) / 'run/v1-health.jsonl')
    if include_journal:
        lines.extend(_journal())
    reports = []
    for line in lines:
        try:
            value = parse_json(line)
        except (ValueError, RecursionError):
            continue
        if (not isinstance(value, dict) or value.get('schema') != 1 or
                value.get('source') != 'openmower-v1-bridge' or
                type(value.get('observed_unix_sec')) is not int):
            continue
        report = {key: value[key] for key in NATIVE_FIELDS & value.keys()
                  if type(value[key]) in (int, bool) and 0 <= value[key] <= 2**64 - 1}
        report.update(at=value['observed_unix_sec'], code=safe_code(value.get('code')) or 'COMPONENT_ERROR')
        reports.append(report)
    return max(reports, key=lambda report: report['at'], default=None)


def sound_health(root, config, now):
    """Check enabled V2 sound status and flag a missing, invalid or expired heartbeat."""
    hardware = config.get('hardware', {})
    profile = hardware.get('profile') if isinstance(hardware, dict) else None
    if profile != 'v2':
        return None
    sound = config
    for key in ('firmware', 'services', 'sound'):
        sound = sound.get(key, {}) if isinstance(sound, dict) else {}
    if not isinstance(sound, dict) or sound.get('enabled') is not True:
        return None
    try:
        record = parse_json(read_limited(root / 'run/sound-health.json', 2048))
        if (isinstance(record, dict) and record.get('schema') == 1 and record.get('source') == 'sound_sync'
                and type(record.get('at')) in (int, float) and 0 <= now - record['at'] <= NATIVE_MAX_AGE
                and type(record.get('missing')) is int and 0 <= record['missing'] <= 9999
                and record.get('code') in ('WAITING', 'SYNCING', 'READY', 'SOUND_SYNC_FAILED',
                                           'SOUND_SYNC_BUSY', 'SOUND_DEVICE_UNREACHABLE',
                                           'SOUND_CLIPS_UNAVAILABLE', 'SOUND_VOLUME_UNCONFIRMED')):
            return record
    except (OSError, ValueError, OverflowError, RecursionError):
        pass
    return {'at': now, 'code': 'SOUND_STATUS_STALE', 'missing': 0}


def _paths(config):
    """Resolve board and controller serial paths, giving bridge overrides precedence."""
    hardware = config.get('hardware', {})
    services = config.get('firmware', {}).get('services', {})
    drive = services.get('diff_drive', {})
    overrides = hardware.get('bridge', {})
    return {'mainboard': overrides.get('board_port'),
            'left ESC': overrides.get('left.port', drive.get('left_xesc', {}).get('serial_port')),
            'right ESC': overrides.get('right.port', drive.get('right_xesc', {}).get('serial_port')),
            'blade ESC': overrides.get('blade.port', drive.get('mower_xesc', {}).get('serial_port'))}


def serial_checks(config):
    """Report missing or inaccessible character devices without opening the ports."""
    checks = {}
    try:
        paths = _paths(config)
    except AttributeError:
        return checks
    for component, path in paths.items():
        if isinstance(path, str) and path.startswith('/dev/'):
            try:
                mode = Path(path).stat().st_mode
                if not stat.S_ISCHR(mode):
                    checks[component] = 'SERIAL_PORT_MISSING'
                elif not os.access(path, os.R_OK | os.W_OK):
                    checks[component] = 'SERIAL_PORT_PERMISSION'
            except PermissionError:
                checks[component] = 'SERIAL_PORT_PERMISSION'
            except OSError:
                checks[component] = 'SERIAL_PORT_MISSING'
    return checks


def _status_record(path):
    """Load a bounded diagnostics snapshot or fall back to empty observations."""
    try:
        value = parse_json(read_limited(path, 49152))
        if isinstance(value, dict) and value.get('schema') == 1 and isinstance(value.get('observations'), dict):
            return value
    except (OSError, ValueError, RecursionError):
        pass
    return {'observations': {}, 'faults': []}


def _map_check(path):
    """Check map collections and return any fault code and available content revision."""
    try:
        raw = read_limited(path, 4 * 1024 * 1024)
        document = parse_json(raw)
        if not isinstance(document, dict) or not all(isinstance(document.get(key), list)
                                                      for key in ('areas', 'docking_stations')):
            return 'MAP_INVALID', None
        canonical = json.dumps(document, ensure_ascii=False, allow_nan=False, sort_keys=True, separators=(',', ':'))
        return (None if document['areas'] else 'NO_MOWING_AREA', hashlib.sha256(canonical.encode()).hexdigest())
    except FileNotFoundError:
        return 'MAP_UNAVAILABLE', None
    except (ValueError, OSError, RecursionError):
        return 'MAP_INVALID', None


def _remaining_storage(root):
    """Flag a filesystem with less than 1 MiB free or no available inodes."""
    try:
        path = root
        while not path.exists() and path != path.parent:
            path = path.parent
        info = os.statvfs(path)
        return bool(info.f_bavail * info.f_frsize < 1024 * 1024 or
                    (info.f_files > 0 and info.f_favail == 0))
    except OSError:
        return False


def assess(config_path, data_dir, map_path=None, *, observations=None, previous=None,
           include_journal=False, ntrip_enabled=False, now=None):
    """Combine local checks and timestamped observations into an ordered fault snapshot."""
    now = time.time() if now is None else now
    root = Path(data_dir)
    try:
        _, config = read_config(config_path)
    except (OSError, ValueError, RecursionError):
        config = {}
    profile = config.get('hardware', {})
    v1 = isinstance(profile, dict) and profile.get('profile') == 'v1'
    if previous is None:
        previous = _status_record(root / 'run/diagnostics.json')
    observations = previous['observations'] if observations is None else observations
    previous_faults = {event.get('code'): event for event in previous.get('faults', [])
                       if isinstance(event, dict) and isinstance(event.get('code'), str)}
    native = native_health(root, include_journal)
    native_current = native is not None and 0 <= now - native['at'] <= NATIVE_MAX_AGE
    map_code, revision = _map_check(Path(map_path) if map_path else root / 'map.json')
    faults = {}
    live = {}
    safe_observations = {}

    def add(code, source, stamp=None, **details):
        """Keep the first observation per known fault and carry forward its onset time."""
        if code not in FAULTS or code in faults:
            return
        if stamp is None:
            stamp = now
        previous_first = previous_faults.get(code, {}).get('first_seen', stamp)
        first = previous_first if type(previous_first) in (float, int) and 0 <= previous_first <= stamp else stamp
        faults[code] = {'code': code, 'source': source, 'first_seen': first, 'last_seen': stamp,
                        'age_seconds': round(max(0, now - stamp), 1), **asdict(FAULTS[code]), 'observed': details}

    # Keep a filtered snapshot for diagnostics even when an observation has expired.
    # Only the live subset can establish readiness.
    fields = {
        'hardware': {'code', 'online', 'emergency_known', 'emergency_latched', 'emergency_active', 'drive_ready',
                     'blade_feedback_valid', 'dock_contact', 'charging', 'battery_low', 'motor_hot', 'rain'},
        'localization': {'code', 'position_valid', 'heading_valid', 'odometry_valid', 'dock_pose_valid'},
        'mission': {'code', 'state', 'start_allowed', 'navigation_ready', 'navigation_observation',
                    'has_job', 'blade_off_test', 'rejections'},
        'ntrip': {'code', 'rtcm_recent'},
        'gateway': {'local_connected', 'owner_connected'},
    }
    for source in STATUSES:
        value = observations.get(source)
        if not isinstance(value, dict) or type(value.get('at')) not in (int, float):
            continue
        report = {'at': value['at']}
        for key in fields[source]:
            item = value.get(key)
            if key == 'navigation_observation':
                if value.get('navigation_ready') is False and isinstance(item, str) and item in NAVIGATION_OBSERVATIONS:
                    report[key] = item
            elif isinstance(item, bool):
                report[key] = item
            elif key == 'code':
                if source == 'ntrip':
                    report[key] = item if isinstance(item, str) and item in NTRIP_CODES else ''
                else:
                    report[key] = safe_code(item)
            elif key == 'state' and isinstance(item, str) and item in KNOWN_STATES:
                report[key] = item
            elif key == 'rejections' and isinstance(item, list):
                report[key] = list(dict.fromkeys(code for raw in item[:48]
                                                  if (code := safe_code(raw)) in FAULTS))
        safe_observations[source] = report
        if 0 <= now - report['at'] <= MAX_AGE:
            live[source] = report

    hardware = live.get('hardware', {})
    localization = live.get('localization', {})
    mission = live.get('mission', {})
    ntrip = live.get('ntrip', {})
    gateway = live.get('gateway', {})
    stale_hardware = safe_observations.get('hardware', {})
    # A stale status cannot clear a reported latch. Insert this fault first so it
    # takes precedence over link failures in the operator summary.
    if hardware.get('emergency_active') or stale_hardware.get('emergency_latched'):
        add('HARDWARE_EMERGENCY', 'hardware', stale_hardware['at'], latched=bool(stale_hardware.get('emergency_latched')))
    if v1:
        if native_current:
            observed = {key: value for key, value in native.items() if key not in ('at', 'code')}
            add(native['code'], 'native_bridge', native['at'], **observed)
            errors = {native.get(name) for name in ('board_errno', 'left_errno', 'right_errno', 'blade_errno')}
            if errors & {errno.ENOENT, errno.ENODEV, errno.ENXIO}:
                add('SERIAL_PORT_MISSING', 'native_bridge', native['at'])
            if errors & {errno.EACCES, errno.EPERM}:
                add('SERIAL_PORT_PERMISSION', 'native_bridge', native['at'])
            if native.get('board_frames_rejected', 0) > 0 and not native.get('board_ready'):
                add('SERIAL_FRAMES_CORRUPT', 'native_bridge', native['at'],
                    rejected_frames=native['board_frames_rejected'])
        if include_journal:
            for component, code in serial_checks(config).items():
                add(code, 'local_doctor', component=component)
        if not native_current:
            add('NATIVE_HEALTH_STALE', 'native_bridge', native['at'] if native else now)
    if hardware:
        add(hardware.get('code'), 'hardware', hardware['at'], online=hardware.get('online', False))
        if hardware.get('battery_low'):
            add('BATTERY_LOW', 'hardware', hardware['at'])
        if hardware.get('motor_hot'):
            add('MOTOR_HOT', 'hardware', hardware['at'])
        if hardware.get('rain'):
            add('RAIN_HOLD', 'hardware', hardware['at'])
    else:
        add('HARDWARE_STATUS_STALE', 'hardware', stale_hardware.get('at'))
    if (ntrip_enabled or 'ntrip' in safe_observations) and not ntrip.get('rtcm_recent'):
        add('NTRIP_CORRECTIONS_UNAVAILABLE', 'ntrip', ntrip.get('at'), connection=ntrip.get('code', ''))
    if localization:
        code = localization.get('code')
        if code == 'POSITION_UNAVAILABLE' and localization.get('dock_pose_valid'):
            code = ''
        add(code, 'localization', localization['at'],
            position_valid=localization.get('position_valid', False), heading_valid=localization.get('heading_valid', False))
    if _remaining_storage(root):
        add('STORAGE_EXHAUSTED', 'filesystem')
    if map_code:
        add(map_code, 'map')
    if not mission:
        add('MISSION_STATUS_STALE', 'mission', safe_observations.get('mission', {}).get('at'))
    else:
        code = mission.get('code')
        # When readiness is omitted, start authorization implies the navigation guard passed.
        navigation_ready = mission.get('navigation_ready', mission.get('start_allowed'))
        if code in ('RECORDING_SAVE_FAILED', 'MAP_CLEAR_FAILED'):
            add(code, 'mission', mission['at'], saved_revision=revision)
        elif code != 'NAVIGATION_NOT_READY' or not navigation_ready:
            add(code, 'mission', mission['at'])
        for rejection in mission.get('rejections', []):
            if rejection != 'STOP_MISSION_FIRST':
                add(rejection, 'mission', mission['at'], command_rejected=True)
        nav_fault = faults.get('NAVIGATION_NOT_READY')
        if nav_fault is not None and (observation := mission.get('navigation_observation')):
            nav_fault['observed']['navigation_observation'] = observation
            nav_fault['check'] = f"{NAVIGATION_OBSERVATIONS[observation]}. {nav_fault['check']}"
    if hardware.get('dock_contact') and hardware.get('charging') is False:
        add('DOCK_CHARGING_UNCONFIRMED', 'hardware', hardware['at'], dock_contact=True, charging=False)
    if 'gateway' in safe_observations and 'gateway' not in live:
        add('GATEWAY_STATUS_STALE', 'gateway', safe_observations['gateway']['at'])
    elif gateway.get('local_connected') is False:
        add('BROKER_UNAVAILABLE', 'gateway', safe_observations['gateway']['at'])
    sound = sound_health(root, config, now)
    if sound:
        add(sound['code'], 'sound_sync', sound['at'], missing_clips=sound['missing'])
        if sound['missing']:
            add('SOUND_CLIPS_UNAVAILABLE', 'sound_sync', sound['at'], missing_clips=sound['missing'])
    return {'schema': 1, 'catalog_version': CATALOG_VERSION,
            'first_failure': next(iter(faults), None), 'faults': list(faults.values()),
            'last_seen': now, 'observations': safe_observations,
            'state': mission.get('state', 'Unknown'), 'map_revision': revision,
            'ready_to_start': bool(mission.get('start_allowed')),
            'mainboard_ready': bool(native_current and native.get('board_ready')) if v1 else bool(hardware.get('online')),
            'motor_stop': 'unconfirmed',
            'native_service': native_service_state() if v1 and include_journal else None}


def support_view(status):
    """Select support fields while leaving journal lines, IDs and timestamps on the mower."""
    return {'schema': 1, 'catalog_version': CATALOG_VERSION, 'state': status['state'],
            'mainboard_ready': status['mainboard_ready'], 'motor_stop': status['motor_stop'],
            'faults': [{**{key: event[key] for key in ('code', 'source', 'severity', 'age_seconds')},
                        'observed': {key: val for key, val in event['observed'].items() if key != 'saved_revision'}}
                       for event in status['faults'][:40]]}
