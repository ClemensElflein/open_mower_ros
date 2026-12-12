"""Bounded local I/O for the diagnostics tools."""

import json
import os
import stat
import tempfile
from pathlib import Path

import yaml


def read_limited(path, limit):
    """Read a regular file, rejecting content past the supplied byte limit."""
    with os.fdopen(os.open(path, os.O_RDONLY | os.O_NONBLOCK), 'rb') as stream:
        if not stat.S_ISREG(os.fstat(stream.fileno()).st_mode):
            raise ValueError('Expected a regular file')
        data = stream.read(limit + 1)
    if len(data) > limit:
        raise ValueError('File exceeds the diagnostic size limit')
    return data


def json_bytes(value):
    """Encode compact UTF-8 JSON with a trailing newline and reject nonfinite numbers."""
    return json.dumps(value, separators=(',', ':'), allow_nan=False).encode() + b'\n'


def parse_json(raw):
    """Decode diagnostic JSON while rejecting ambiguous objects and invalid constants."""
    def unique(pairs):
        """Build a JSON object only when its keys are distinct."""
        result = {}
        for key, value in pairs:
            if key in result:
                raise ValueError('Duplicate JSON field')
            result[key] = value
        return result

    def reject_constant(_):
        """Reject nonstandard NaN and infinity literals."""
        raise ValueError('Invalid JSON number')

    return json.loads(raw, object_pairs_hook=unique, parse_constant=reject_constant)


def atomic_write(path, data):
    """Atomically replace private diagnostic state and sync the directory entry."""
    path = Path(path)
    path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    fd, temp = tempfile.mkstemp(prefix=f'.{path.name}.', dir=path.parent)
    try:
        with os.fdopen(fd, 'wb') as stream:
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temp, path)
        sync_directory(path.parent)
    finally:
        Path(temp).unlink(missing_ok=True)


def sync_directory(path):
    """Flush pending file creation, rename or removal in the specified directory."""
    fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


class UniqueKeys(yaml.SafeLoader):
    """Keep strict diagnostic YAML parsing local to this loader."""
    pass


def _unique_yaml(loader, node):
    """Reject duplicate or non-text configuration keys while constructing a mapping."""
    result = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node)
        if not isinstance(key, str) or key in result:
            raise ValueError('Invalid or duplicate configuration field')
        result[key] = loader.construct_object(value_node)
    return result


UniqueKeys.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _unique_yaml)


def read_config(path):
    """Return original file bytes and a checked YAML mapping for revision-aware updates."""
    raw = read_limited(path, 1024 * 1024)
    try:
        document = yaml.load(raw, Loader=UniqueKeys)
    except yaml.YAMLError:
        raise ValueError('Invalid configuration YAML') from None
    if not isinstance(document, dict):
        raise ValueError('Configuration must be a mapping')
    return raw, document
