"""Allowlisted application settings stored in the installation YAML."""

import fcntl
import hashlib
from dataclasses import dataclass
from pathlib import Path

import yaml
from openmower_diagnostics.local import atomic_write, read_config

from .wire import RpcError


@dataclass(frozen=True)
class Field:
    label: str
    description: str
    default: bool | int | float
    low: float | None = None
    high: float | None = None
    live: bool = True

    def validate(self, value):
        kind = type(self.default)
        if kind is bool:
            if type(value) is not bool:
                raise ValueError(f'{self.label} must be a boolean')
            return value
        allowed = (int,) if kind is int else (int, float)
        if type(value) not in allowed or not self.low <= value <= self.high:
            raise ValueError(f'{self.label} must be a {kind.__name__} from {self.low} to {self.high}')
        return kind(value)

    def metadata(self):
        types = {bool: 'boolean', int: 'integer', float: 'number'}
        metadata = {'title': self.label, 'description': self.description, 'type': types[type(self.default)],
                    'default': self.default, 'live_editable': self.live,
                    'apply_mode': 'idle' if self.live else 'restart'}
        if self.low is not None:
            metadata.update(minimum=self.low, maximum=self.high)
        return metadata


FIELDS = {
    'outline_count': Field('Outline count', 'Number of passes around each mowing area.', 1, 0, 255),
    'outline_overlap_count': Field('Outline overlap count',
                                   'Number of outline passes that may overlap the fill.', 0, 0, 255),
    'outline_offset': Field('Outline offset (m)',
                            'Adjust the path offset from the perimeter before applying clearance.', 0.0, -1.0, 100.0),
    'mow_angle_degrees': Field('Mowing angle offset (degrees)',
                               'Adjust the direction of the fill passes.', 0.0, -360, 360),
    'mow_angle_increment_degrees': Field('Angle increment (degrees)',
                                         'Rotate the fill direction after completing a job.', 0.0, -360, 360),
    'manual_pause_mowing': Field('Pause mowing',
                                 'Hold mowing until the pause is released.', False),
    'gps_timeout': Field('GPS loss timeout (s)',
                         'Set the time before pausing a job after localization becomes unavailable.', 0.0, 0.0, 60.0),
    'max_position_accuracy': Field('Position accuracy limit (m)',
                                   'Require position uncertainty at or below this limit.', 0.2, 0.01, 1.0),
    'docking_extra_time': Field('Extra docking contact time (s)',
                                'Set the extra time for verifying a docking contact.', 0.0, 0.0, 1.0),
    'add_fake_obstacle': Field('Approach obstacle',
                               'Use a temporary obstacle to guide the approach to a pass.', False),
    'randomize_mow_motor_direction': Field('Alternate blade rotation',
                                           'Select a blade direction per job on approved reversible hardware.', False),
    'max_first_point_attempts': Field('Path approach attempts',
                                      'Limit retries to reach the beginning of a pass.', 3, 1, 10),
    'dock_contact_search_distance': Field('Dock search distance (m)',
                                          'Maximum contact search distance beyond the dock pose.', 0.12, 0.0, 100.0, live=False),
    'dock_approach_distance': Field('Dock approach distance (m)',
                                    'Distance from the dock pose to the approach pose.', 1.0, 0.01, 5.0, live=False),
    'dock_retry_limit': Field('Dock retries', 'Maximum retries after missing contact.',
                              2, 0, 10, live=False),
    'docking_redock': Field('Redock after contact loss',
                            'Retry docking if a docked mower loses contact.', False, live=False),
    'docking_waiting_time': Field('Dock wait (s)',
                                  'Wait before beginning the docking maneuver.', 0.0, 0.0, 60.0, live=False),
    'undocking_waiting_time': Field('Undock wait (s)',
                                    'Wait before beginning the undocking maneuver.', 0.0, 0.0, 60.0, live=False),
    'undock_angled_distance': Field('Angled undock distance (m)',
                                    'Distance to back out during the second stage of undocking.',
                                    0.0, 0.0, 100.0, live=False),
    'undock_angle_degrees': Field('Undock angle (degrees)',
                                  'Heading change during the second stage of undocking.', 0.0, -90.0, 90.0, live=False),
    'undock_fixed_angle': Field('Fixed undock angle',
                                'Use the configured angle for every undock.', True, live=False),
    'undock_use_curve': Field('Curved undock',
                              'Use a curve in the second stage of undocking.', True, live=False),
    'gps_wait_time': Field('GPS settle time (s)',
                           'Wait for a continuous valid fix before driving.', 0.0, 0.0, 60.0, live=False),
    'rain_mode': Field('Rain response', '0 ignore, 1 dock, 2 dock until dry, 3 pause automatic mode.',
                       0, 0, 3, live=False),
    'mow_angle_offset_is_absolute': Field('Angle relative to east',
                                          'Measure the fill angle from east when enabled.', False, live=False),
}


class Settings:
    def __init__(self, path):
        self.path = Path(path)
        _, config = self.read()
        self.values(config)

    def read(self):
        raw, config = read_config(self.path)
        if type(config.get('schema_version')) is not int or config['schema_version'] != 3:
            raise ValueError('Expected installation configuration schema version 3')
        mission_settings(config)
        return hashlib.sha256(raw).hexdigest(), config

    @staticmethod
    def values(config):
        mission = mission_settings(config)
        return {name: field.validate(mission.get(name, field.default)) for name, field in FIELDS.items()}

    def describe(self):
        revision, config = self.read()
        return {'schema': 1, 'revision': revision, 'values': self.values(config),
                'fields': {name: field.metadata() for name, field in FIELDS.items()}}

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
        return self.normalize(edits, live_only=True)

    def rollback(self, params):
        if not isinstance(params, dict) or set(params) != {'expected_revision'}:
            raise ValueError('Expected the current settings revision')
        expected = params['expected_revision']
        self.validate_revision(expected)
        revision, config = self.read()
        if revision != expected:
            raise conflict(revision)
        values = self.values(config)
        return {name: values[name] for name, field in FIELDS.items() if field.live}

    @staticmethod
    def normalize(edits, *, live_only=False):
        updates = {}
        for name, value in edits.items():
            field = FIELDS.get(name)
            if field is None:
                raise ValueError('A requested parameter is outside the editable settings')
            if live_only and not field.live:
                raise ValueError(f'{field.label} takes effect after restart. Save it using the local owner connection.')
            updates[name] = field.validate(value)
        return updates

    def edit(self, config, edits):
        updates = self.normalize(edits)
        mission_settings(config).update(updates)
        effective = self.values(config)
        if effective['outline_overlap_count'] > effective['outline_count']:
            raise ValueError('Outline overlap count must not exceed outline count')
        return updates


def mission_settings(config):
    nodes = config.setdefault('nodes', {})
    if not isinstance(nodes, dict):
        raise ValueError('Invalid installation node settings')
    mission = nodes.setdefault('mission', {})
    if not isinstance(mission, dict):
        raise ValueError('Invalid mission settings')
    return mission


def conflict(revision):
    return RpcError(-32002, 'Settings changed; read the current revision before saving.',
                    {'reason_code': 'SETTINGS_REVISION_CONFLICT', 'revision': revision})
