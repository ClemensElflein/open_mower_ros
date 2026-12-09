"""Read and atomically edit the legacy vector map."""

import copy
import fcntl
import hashlib
import json
import math
import os
import tempfile
from pathlib import Path


EMPTY_MAP = {'areas': [], 'docking_stations': []}


def _reject_duplicate_keys(pairs):
    obj = {}
    for key, value in pairs:
        if key in obj:
            raise ValueError(f'duplicate map property {key!r}')
        obj[key] = value
    return obj


def _reject_nonfinite(value):
    raise ValueError(f'invalid JSON constant {value}')


def parse_json(raw):
    return json.loads(raw, object_pairs_hook=_reject_duplicate_keys, parse_constant=_reject_nonfinite)


def encode_map(document):
    return json.dumps(document, ensure_ascii=False, allow_nan=False, indent=2) + '\n'


def revision_of(document):
    canonical = json.dumps(document, ensure_ascii=False, allow_nan=False,
                           sort_keys=True, separators=(',', ':'))
    return hashlib.sha256(canonical.encode()).hexdigest()


def _validate_collection(document, key):
    records = document.get(key)
    if not isinstance(records, list):
        raise ValueError(f'{key} must be a list')
    ids = set()
    for record in records:
        if not isinstance(record, dict):
            raise ValueError(f'{key} must contain objects')
        identifier = record.get('id')
        if not isinstance(identifier, str) or not identifier or identifier in ids:
            raise ValueError(f'{key} contains a missing or duplicate ID')
        ids.add(identifier)
        properties = record.get('properties', {})
        if not isinstance(properties, dict):
            raise ValueError(f'{identifier}: properties must be an object')
        for name in ('active', 'mowable'):
            if name in properties and not isinstance(properties[name], bool):
                raise ValueError(f'{identifier}: {name} must be a boolean')
    return ids


def _finite_number(value):
    return type(value) in (float, int) and math.isfinite(value)


def xy(point):
    if not isinstance(point, dict) or not all(_finite_number(point.get(axis)) for axis in ('x', 'y')):
        raise ValueError('map coordinates must contain finite x and y values')
    return point['x'], point['y']


def ring_points(points):
    if not isinstance(points, list):
        raise ValueError('polygon outline must be a list')
    return [xy(point) for point in points]


def validate_document(document):
    if not isinstance(document, dict):
        raise ValueError('map must be an object')
    _validate_collection(document, 'areas')
    dock_ids = _validate_collection(document, 'docking_stations')
    for area in document['areas']:
        identifier = area['id']
        properties = area.get('properties', {})
        if not isinstance(properties.get('type', 'draft'), str):
            raise ValueError(f'{identifier}: type must be a string')
        ring_points(area.get('outline'))
        holes = area.get('holes', [])
        if not isinstance(holes, list):
            raise ValueError(f'{identifier}: holes must be a list')
        for hole in holes:
            ring_points(hole)
    for dock in document['docking_stations']:
        xy(dock.get('position'))
        if not _finite_number(dock.get('heading')):
            raise ValueError(f"{dock['id']}: heading must be finite")
    selected = document.get('selected_dock_id')
    if selected is not None and (not isinstance(selected, str) or selected not in dock_ids):
        raise ValueError('selected_dock_id must name a saved docking station')


def selected_dock(document):
    docks = document['docking_stations']
    if not docks:
        return None
    identifier = document.get('selected_dock_id')
    if identifier is None:
        return docks[0]
    return next(dock for dock in docks if dock['id'] == identifier)


def _sync_directory(path):
    directory = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(directory)
    finally:
        os.close(directory)


def _atomic_write(path, data, mode=0o600):
    fd, temporary = tempfile.mkstemp(prefix=f'.{path.name}.', dir=path.parent)
    try:
        with os.fdopen(fd, 'wb') as stream:
            os.fchmod(stream.fileno(), mode)
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
        _sync_directory(path.parent)
    finally:
        Path(temporary).unlink(missing_ok=True)


class RevisionConflict(ValueError):
    def __init__(self, revision):
        super().__init__('map changed; read the current revision before saving')
        self.revision = revision


class MapStore:
    def __init__(self, path):
        self.path = Path(path).expanduser().resolve()

    def _read(self):
        try:
            raw = self.path.read_bytes()
        except FileNotFoundError:
            if self.path.with_name('map.bag').is_file():
                raise ValueError('map.bag exists without map.json; import the legacy map before editing')
            return copy.deepcopy(EMPTY_MAP), None
        document = parse_json(raw)
        validate_document(document)
        return document, raw

    def read(self):
        document, _ = self._read()
        return document, revision_of(document)

    def save(self, proposed, expected_revision, validate_geometry):
        validate_document(proposed)
        revision = revision_of(proposed)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        lock_path = self.path.with_name(f'{self.path.name}.lock')
        with lock_path.open('a') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            previous, old_bytes = self._read()
            current_revision = revision_of(previous)
            if expected_revision != current_revision:
                raise RevisionConflict(current_revision)
            validate_geometry(proposed, previous)
            if old_bytes is not None:
                if current_revision == revision:
                    with self.path.open('rb') as current:
                        os.fsync(current.fileno())
                    _sync_directory(self.path.parent)
                    return revision
                mode = self.path.stat().st_mode & 0o777
                original = self.path.with_name(f'{self.path.name}.original')
                if not original.exists():
                    _atomic_write(original, old_bytes, mode)
                _atomic_write(self.path.with_name(f'{self.path.name}.bak'), old_bytes, mode)
            else:
                mode = 0o600
            _atomic_write(self.path, encode_map(proposed).encode(), mode)
        return revision

    def write_import(self, document):
        """Install a decoded ROS 1 map once and preserve both original file formats."""
        validate_document(document)
        revision = revision_of(document)
        lock_path = self.path.with_name(f'{self.path.name}.lock')
        with lock_path.open('a') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            if self.path.exists():
                return self.read()[1]
            _atomic_write(self.path, encode_map(document).encode())
        return revision
