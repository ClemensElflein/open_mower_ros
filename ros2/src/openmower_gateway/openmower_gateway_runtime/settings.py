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
    ros_name: str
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
    'outline_count': Field('outline_count', 'Outline count', 'Number of passes around each mowing area.', 1, 0, 255),
    'outline_overlap_count': Field('outline_overlap_count', 'Outline overlap count',
                                   'Number of outline passes that may overlap the fill.', 0, 0, 255),
    'outline_offset': Field('outline_offset', 'Outline offset (m)',
                            'Adjust the path offset from the perimeter before applying clearance.', 0.0, -1.0, 100.0),
    'mow_angle_offset': Field('mow_angle_degrees', 'Mowing angle offset (degrees)',
                              'Adjust the direction of the fill passes.', 0.0, -360, 360),
    'mow_angle_increment': Field('mow_angle_increment_degrees', 'Angle increment (degrees)',
                                 'Rotate the fill direction after completing a job.', 0.0, -360, 360),
    'manual_pause_mowing': Field('manual_pause_mowing', 'Pause mowing',
                                 'Hold mowing until the pause is released.', False),
    'gps_timeout': Field('gps_timeout', 'GPS loss timeout (s)',
                         'Set the time before pausing a job after localization becomes unavailable.', 0.0, 0.0, 60.0),
    'max_position_accuracy': Field('max_position_accuracy', 'Position accuracy limit (m)',
                                    'Require position uncertainty at or below this limit.', 0.2, 0.01, 1.0),
    'docking_extra_time': Field('docking_extra_time', 'Extra docking contact time (s)',
                                'Set the extra time for verifying a docking contact.', 0.0, 0.0, 1.0),
    'add_fake_obstacle': Field('add_fake_obstacle', 'Approach obstacle',
                               'Use a temporary obstacle to guide the approach to a pass.', False),
    'randomize_mow_motor_direction': Field('randomize_mow_motor_direction', 'Alternate blade rotation',
                                          'Select a blade direction per job on approved reversible hardware.', False),
    'max_first_point_attempts': Field('max_first_point_attempts', 'Path approach attempts',
                                      'Limit retries to reach the beginning of a pass.', 3, 1, 10),
    'docking_distance': Field('dock_contact_search_distance', 'Dock search distance (m)',
                              'Maximum contact search distance beyond the dock pose.', 0.12, 0.0, 100.0, live=False),
    'docking_approach_distance': Field('dock_approach_distance', 'Dock approach distance (m)',
                                       'Distance from the dock pose to the approach pose.', 1.0, 0.01, 5.0, live=False),
    'docking_retry_count': Field('dock_retry_limit', 'Dock retries', 'Maximum retries after missing contact.',
                                  2, 0, 10, live=False),
    'docking_redock': Field('docking_redock', 'Redock after contact loss',
                            'Retry docking if a docked mower loses contact.', False, live=False),
    'docking_waiting_time': Field('docking_waiting_time', 'Dock wait (s)',
                                   'Wait before beginning the docking maneuver.', 0.0, 0.0, 60.0, live=False),
    'undocking_waiting_time': Field('undocking_waiting_time', 'Undock wait (s)',
                                     'Wait before beginning the undocking maneuver.', 0.0, 0.0, 60.0, live=False),
    'undock_angled_distance': Field('undock_angled_distance', 'Angled undock distance (m)',
                                    'Distance to back out during the second stage of undocking.',
                                    0.0, 0.0, 100.0, live=False),
    'undock_angle': Field('undock_angle_degrees', 'Undock angle (degrees)',
                          'Heading change during the second stage of undocking.', 0.0, -90.0, 90.0, live=False),
    'undock_fixed_angle': Field('undock_fixed_angle', 'Fixed undock angle',
                                'Use the configured angle for every undock.', True, live=False),
    'undock_use_curve': Field('undock_use_curve', 'Curved undock',
                              'Use a curve in the second stage of undocking.', True, live=False),
    'gps_wait_time': Field('gps_wait_time', 'GPS settle time (s)',
                           'Wait for a continuous valid fix before driving.', 0.0, 0.0, 60.0, live=False),
    'rain_mode': Field('rain_mode', 'Rain response', '0 ignore, 1 dock, 2 dock until dry, 3 pause automatic mode.',
                       0, 0, 3, live=False),
    'mow_angle_offset_is_absolute': Field('mow_angle_offset_is_absolute', 'Angle relative to east',
                                          'Measure the fill angle from east when enabled.', False, live=False),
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
                info['live_editable'] = False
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
        return self.normalize(config, edits, live_only=True)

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
                if field.live and field.ros_name not in overrides}

    @staticmethod
    def normalize(config, edits, *, live_only=False):
        _, overrides = nested(config)
        updates = {}
        for full, value in edits.items():
            field = FIELDS.get(full.removeprefix(PREFIX)) if full.startswith(PREFIX) else None
            if field is None:
                raise ValueError('A requested parameter is outside the editable settings')
            if live_only and not field.live:
                raise ValueError(f'{field.label} takes effect after restart. Save it using the local owner connection.')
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
