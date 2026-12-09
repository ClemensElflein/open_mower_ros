"""Fixed LOW categories and independently operated deployment enrollment."""

import base64
import hashlib
import os
from pathlib import Path
import re
import stat

from .local import parse_json

LOW_DEPLOYMENT = Path('/etc/openmower/telemetry-low-deployment.json')
LOW_CODEC = Path('/usr/local/bin/openmower-low-telemetry')
WINDOW = 86400
MIN_BATCH = 100
MIN_CELL = 20
MAX_DAP_BYTES = 4096
MAX_ATTEMPTS = 3
CATEGORIES = {
    'hardware_feedback': ('available', 'feedback_fault'),
    'esc_heat': ('normal', 'hot'),
    'gnss_position': ('unqualified', 'qualified'),
}
FAULT_CODES = frozenset({'V1_MAINBOARD_STALE', 'V1_MAINBOARD_PORT', 'XBOT_PEER_UNAVAILABLE',
                         'HARDWARE_STATUS_STALE', 'HARDWARE_DRIVE_FEEDBACK'})


def root_deployment(path):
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
    if not isinstance(config, str) or re.fullmatch(r'[a-fA-F0-9]{82}', config) is None:
        raise ValueError('Invalid DAP HPKE key')
    data = bytes.fromhex(config)
    # DAP-09 HpkeConfig with RFC 9180 X25519, HKDF-SHA256 and AES-128-GCM.
    if data[1:9] != bytes.fromhex('0020000100010020'):
        raise ValueError('Unexpected DAP HPKE suite')
    return data[9:]


def task_id(value):
    if not isinstance(value, str) or re.fullmatch(r'[A-Za-z0-9_-]{43}', value) is None:
        raise ValueError('Invalid DAP task ID')
    decoded = base64.urlsafe_b64decode(value + '=')
    if base64.urlsafe_b64encode(decoded).decode().rstrip('=') != value:
        raise ValueError('Noncanonical DAP task ID')
    return decoded


def low_deployment(https_address, path=LOW_DEPLOYMENT):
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
    if not isinstance(packet, bytes) or not 24 < len(packet) <= MAX_DAP_BYTES:
        raise ValueError('Invalid DAP packet')
    timestamp = int.from_bytes(packet[16:24], 'big')
    if not timestamp or timestamp % WINDOW:
        raise ValueError('Invalid DAP report window')
    return timestamp
