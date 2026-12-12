"""Fixed LOW categories and independently operated deployment enrollment."""

import base64
import hashlib
import os
from pathlib import Path
import re
import stat

from .local import parse_json

#: Root-managed enrollment policy for LOW telemetry.
LOW_DEPLOYMENT = Path('/etc/openmower/telemetry-low-deployment.json')
#: Installed helper that encodes individual contributions as DAP reports.
LOW_CODEC = Path('/usr/local/bin/openmower-low-telemetry')
#: Duration in seconds of each aligned aggregation interval.
WINDOW = 86400
#: Minimum aggregate batch size required by the enrollment policy.
MIN_BATCH = 100
#: Minimum cell count required by the enrollment policy.
MIN_CELL = 20
#: Upper size bound in bytes for a single encoded DAP report.
MAX_DAP_BYTES = 4096
#: Upload attempt budget for each queued contribution.
MAX_ATTEMPTS = 3
#: Binary metric labels ordered by the bin index passed to the encoder.
CATEGORIES = {
    'hardware_feedback': ('available', 'feedback_fault'),
    'esc_heat': ('normal', 'hot'),
    'gnss_position': ('unqualified', 'qualified'),
}
#: Hardware observations that select the feedback fault category.
FAULT_CODES = frozenset({'V1_MAINBOARD_STALE', 'V1_MAINBOARD_PORT', 'XBOT_PEER_UNAVAILABLE',
                         'HARDWARE_STATUS_STALE', 'HARDWARE_DRIVE_FEEDBACK'})


def root_deployment(path):
    """Check file ownership, permissions and size and return policy data and its digest."""
    flags = os.O_RDONLY | os.O_NONBLOCK | os.O_NOFOLLOW
    with os.fdopen(os.open(path, flags), 'rb') as stream:
        metadata = os.fstat(stream.fileno())
        if not stat.S_ISREG(metadata.st_mode) or metadata.st_uid != 0 or metadata.st_mode & 0o022:
            raise ValueError('Deployment policy must be root owned')
        raw = stream.read(8193)
    if len(raw) > 8192:
        raise ValueError('Deployment policy exceeds its size limit')
    return parse_json(raw), hashlib.sha256(raw).hexdigest()


def hpke_key(config):
    """Validate the supported DAP HPKE configuration and extract its public key bytes."""
    if not isinstance(config, str) or re.fullmatch(r'[a-fA-F0-9]{82}', config) is None:
        raise ValueError('Invalid DAP HPKE key')
    data = bytes.fromhex(config)
    # DAP-09 HpkeConfig with RFC 9180 X25519, HKDF-SHA256 and AES-128-GCM.
    if data[1:9] != bytes.fromhex('0020000100010020'):
        raise ValueError('Unexpected DAP HPKE suite')
    return data[9:]


def task_id(value):
    """Decode a canonically encoded, unpadded base64url DAP task identifier."""
    if not isinstance(value, str) or re.fullmatch(r'[A-Za-z0-9_-]{43}', value) is None:
        raise ValueError('Invalid DAP task ID')
    decoded = base64.urlsafe_b64decode(value + '=')
    if base64.urlsafe_b64encode(decoded).decode().rstrip('=') != value:
        raise ValueError('Noncanonical DAP task ID')
    return decoded


def low_deployment(https_address, path=LOW_DEPLOYMENT):
    """Return the checked deployment and revision, or an empty mapping to disable LOW."""
    try:
        value, revision = root_deployment(path)
        fields = {'schema', 'protocol', 'leader', 'helper', 'relay', 'leader_operator', 'helper_operator',
                  'relay_operator', 'key_config', 'tasks', 'min_batch', 'min_cell', 'window_seconds'}
        if (set(value) != fields or type(value['schema']) is not int or
                value['schema'] != 1 or value['protocol'] != 'DAP-09+RFC9458'):
            return {}
        destinations = [https_address(value[name]) for name in ('leader', 'helper', 'relay')]
        operators = tuple(value[name] for name in ('leader_operator', 'helper_operator', 'relay_operator'))
        if (len({item.hostname.rstrip('.') for item in destinations}) != 3 or
                not all(isinstance(item, str) and 1 <= len(item.strip()) <= 80 for item in operators) or
                len({item.strip().casefold() for item in operators}) != 3 or
                re.fullmatch(r'(?:[\da-fA-F]{2}){16,1024}', value['key_config']) is None or
                type(value['min_batch']) is not int or value['min_batch'] != MIN_BATCH or
                type(value['min_cell']) is not int or value['min_cell'] != MIN_CELL or
                value['window_seconds'] != WINDOW):
            return {}
        tasks = value['tasks']
        if not isinstance(tasks, dict) or not tasks or not tasks.keys() <= CATEGORIES.keys():
            return {}
        identifiers, leader_keys, helper_keys = set(), set(), set()
        for task in tasks.values():
            if not isinstance(task, dict) or set(task) != {'task', 'leader_hpke', 'helper_hpke'}:
                return {}
            identifier = task_id(task['task'])
            if identifier in identifiers:
                return {}
            identifiers.add(identifier)
            leader_keys.add(hpke_key(task['leader_hpke']))
            helper_keys.add(hpke_key(task['helper_hpke']))
        if leader_keys & helper_keys:
            return {}
        return {**value, 'revision': revision}
    except (OSError, ValueError, TypeError, RecursionError):
        return {}


def packet_window(packet):
    """Read the aligned window start in Unix seconds from a bounded DAP report."""
    if not isinstance(packet, bytes) or not 24 < len(packet) <= MAX_DAP_BYTES:
        raise ValueError('Invalid DAP packet')
    timestamp = int.from_bytes(packet[16:24], 'big')
    if not timestamp or timestamp % WINDOW:
        raise ValueError('Invalid DAP report window')
    return timestamp
