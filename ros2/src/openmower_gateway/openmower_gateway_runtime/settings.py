"""Allowlisted application settings stored in the installation YAML."""

import fcntl
import hashlib
import math
from dataclasses import dataclass
from pathlib import Path

import yaml
from openmower_diagnostics.local import atomic_write, read_config

from .wire import RpcError


@dataclass(frozen=True)
class Field:
    ros_name: str
    label: str
    kind: type
    low: float
    high: float
    default: int | float

    def validate(self, value):
        allowed = (int,) if self.kind is int else (int, float)
        if type(value) not in allowed or not self.low <= value <= self.high or not math.isfinite(value):
            raise ValueError(f'{self.label} must be a {self.kind.__name__} from {self.low} to {self.high}')
        return self.kind(value)

    def metadata(self):
        return {'title': self.label, 'type': 'integer' if self.kind is int else 'number',
                'minimum': self.low, 'maximum': self.high, 'default': self.default,
                'live_editable': True}


FIELDS = {
    'outline_count': Field('outline_count', 'Outline count', int, 0, 32, 1),
    'outline_overlap_count': Field('outline_overlap_count', 'Outline overlap count', int, 0, 32, 0),
    'outline_offset': Field('outline_offset', 'Outline offset (m)', float, 0, 100, 0.0),
    'mow_angle_offset': Field('mow_angle_degrees', 'Mowing angle offset (degrees)', float, -360, 360, 0.0),
    'mow_angle_increment': Field('mow_angle_increment_degrees', 'Angle increment (degrees)', float, -360, 360, 0.0),
}
PREFIX = '/mower_logic/'


class Settings:
    def __init__(self, path):
        self.path = Path(path)
        _, config = self.read()
        self.values(config)

    def read(self):
        raw, config = read_config(self.path)
        if type(config.get('schema_version')) is not int or config['schema_version'] != 2:
            raise ValueError('Expected installation configuration schema version 2')
        nested(config)
        return hashlib.sha256(raw).hexdigest(), config

    @staticmethod
    def values(config):
        logic, overrides = nested(config)
        values = {}
        for name, field in FIELDS.items():
            value = overrides.get(field.ros_name, logic.get(name, field.default))
            values[PREFIX + name] = field.validate(value)
        return values

    def describe(self):
        revision, config = self.read()
        _, overrides = nested(config)
        values = self.values(config)
        schema = {}
        for name, field in FIELDS.items():
            info = field.metadata()
            if field.ros_name in overrides:
                info['readOnly'] = True
                info['reason_code'] = 'NODE_OVERRIDE'
            schema[PREFIX + name] = info
        return {'schema': 1, 'revision': revision, 'values': values, 'fields': schema}

    def preview(self, params):
        revision, config = self.read()
        expected, edits = self.input(params, require_revision=False)
        if expected is not None and revision != expected:
            raise conflict(revision)
        updates = self.edit(config, edits)
        return {'schema': 1, 'revision': revision, 'params': updates, 'values': self.values(config)}

    def save(self, params):
        expected, edits = self.input(params, require_revision=True)
        # Shared with the CLI writer and diagnostics Privacy. The read and
        # compare must occur under the lock before writing the merged YAML.
        with self.path.with_name('.' + self.path.name + '.lock').open('a') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            revision, config = self.read()
            if revision != expected:
                raise conflict(revision)
            old_values = self.values(config)
            updates = self.edit(config, edits)
            current = self.values(config)
            if old_values != current:
                body = yaml.safe_dump(config, sort_keys=False, allow_unicode=True).encode()
                atomic_write(self.path, body)
                revision = hashlib.sha256(body).hexdigest()
        return {'schema': 1, 'revision': revision, 'params': updates, 'values': current, 'saved': True}

    @staticmethod
    def input(params, require_revision):
        if not isinstance(params, dict) or set(params) - {'params', 'expected_revision'}:
            raise ValueError('Expected params and optional expected_revision')
        expected = params.get('expected_revision')
        if require_revision or expected is not None:
            Settings.validate_revision(expected)
        edits = params.get('params')
        if not isinstance(edits, dict) or not 1 <= len(edits) <= len(FIELDS):
            raise ValueError('Expected a nonempty object of editable parameter values')
        return expected, edits

    @staticmethod
    def validate_revision(expected):
        if (not isinstance(expected, str) or len(expected) != 64 or
                any(char not in '0123456789abcdef' for char in expected)):
            raise ValueError('Read the current settings revision first')

    def session_edits(self, params):
        expected, edits = self.input(params, require_revision=False)
        revision, config = self.read()
        if expected is not None and revision != expected:
            raise conflict(revision)
        return self.normalize(config, edits)

    def rollback(self, params):
        if not isinstance(params, dict) or set(params) != {'expected_revision'}:
            raise ValueError('Expected the current settings revision')
        expected = params['expected_revision']
        self.validate_revision(expected)
        revision, config = self.read()
        if revision != expected:
            raise conflict(revision)
        _, overrides = nested(config)
        values = self.values(config)
        return {PREFIX + name: values[PREFIX + name] for name, field in FIELDS.items()
                if field.ros_name not in overrides}

    @staticmethod
    def normalize(config, edits):
        _, overrides = nested(config)
        updates = {}
        for full, value in edits.items():
            field = FIELDS.get(full.removeprefix(PREFIX)) if full.startswith(PREFIX) else None
            if field is None:
                raise ValueError('A requested parameter is outside the editable settings')
            if field.ros_name in overrides:
                raise ValueError(f'{field.label} is set by a node override')
            updates[full] = field.validate(value)
        return updates

    def edit(self, config, edits):
        logic, _ = nested(config)
        updates = self.normalize(config, edits)
        for full, value in updates.items():
            logic[full.removeprefix(PREFIX)] = value
        effective = self.values(config)
        if effective[PREFIX + 'outline_overlap_count'] > effective[PREFIX + 'outline_count']:
            raise ValueError('Outline overlap count must not exceed outline count')
        return updates


def nested(config):
    params = config.setdefault('parameters', {})
    nodes = config.get('nodes', {})
    if not isinstance(params, dict) or not isinstance(nodes, dict):
        raise ValueError('Invalid installation settings maps')
    logic = params.setdefault('mower_logic', {})
    overrides = nodes.get('mission', {})
    if not isinstance(logic, dict) or not isinstance(overrides, dict):
        raise ValueError('Invalid mission settings maps')
    return logic, overrides


def conflict(revision):
    return RpcError(-32002, 'Settings changed; read the current revision before saving.',
                    {'reason_code': 'SETTINGS_REVISION_CONFLICT', 'revision': revision})
