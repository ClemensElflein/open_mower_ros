"""Offline import of an old map.bag using the message definitions in the bag."""

import argparse
import math
import sys
import uuid
from pathlib import Path

from .storage import MapStore


NAMESPACE = uuid.UUID('c042f60b-9681-4cca-83b8-b2040d8cfa8e')
TYPES = {'mowing_areas': 'mow', 'navigation_areas': 'nav'}


def area_document(polygon, identifier, kind, name=''):
    properties = {'type': kind}
    if name:
        properties['name'] = name
    return {'id': str(uuid.uuid5(NAMESPACE, identifier)), 'properties': properties,
            'outline': [{'x': float(point.x), 'y': float(point.y)} for point in polygon.points]}


def dock_document(pose, identifier):
    q = pose.orientation
    length = math.hypot(q.x, q.y, q.z, q.w)
    if not math.isfinite(length) or length < 1e-6:
        raise ValueError('legacy docking pose quaternion is invalid')
    x, y, z, w = (v / length for v in (q.x, q.y, q.z, q.w))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return {'id': str(uuid.uuid5(NAMESPACE, identifier)), 'properties': {'name': 'Docking Station'},
            'position': {'x': float(pose.position.x), 'y': float(pose.position.y)}, 'heading': yaw}


def import_map(directory):
    directory = Path(directory).expanduser().resolve()
    store = MapStore(directory / 'map.json')
    if store.path.exists():
        return store.read()[1]
    try:
        from rosbags.highlevel import AnyReader, AnyReaderError
    except ImportError as error:
        raise ValueError('offline ROS 1 bag import requires the rosbags Python package') from error
    source = directory / 'map.bag'
    try:
        document = _read_bag(AnyReader([source]))
    except AnyReaderError as error:
        raise ValueError(f'Cannot decode {source.name}: {error}') from error
    return store.write_import(document)


def _read_bag(reader):
    with reader:
        topics = {key: [] for key in (*TYPES, 'docking_point')}
        connections = [connection for connection in reader.connections if connection.topic.strip('/') in topics]
        if not connections:
            raise ValueError('legacy bag has no map or docking topics')
        for connection, stamp, raw in reader.messages(connections=connections):
            topic = connection.topic.strip('/')
            message = reader.deserialize(raw, connection.msgtype)
            identifier = f'{topic}:{stamp}:{len(topics[topic])}'
            if topic == 'docking_point':
                if connection.msgtype != 'geometry_msgs/msg/Pose':
                    raise ValueError('legacy docking point has an unexpected message type')
                topics[topic].append(dock_document(message, identifier))
            else:
                if not all(hasattr(message, key) for key in ('area', 'name', 'obstacles')):
                    raise ValueError(f'legacy topic {topic} has an unexpected message type')
                topics[topic].append(area_document(message.area, identifier, TYPES[topic], message.name))
                topics[topic].extend(area_document(hole, f'{identifier}:{index}', 'obstacle')
                                     for index, hole in enumerate(message.obstacles))
    return {'areas': [area for topic in TYPES for area in topics[topic]],
            'docking_stations': topics['docking_point']}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path, help='directory containing map.bag or map.json')
    args = parser.parse_args()
    try:
        print(import_map(args.directory))
    except (ValueError, RuntimeError, OSError) as error:
        print(f'Map import failed: {error}', file=sys.stderr)
        raise SystemExit(1) from error
