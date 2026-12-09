import json
from pathlib import Path

import pytest
from shapely.geometry import Polygon

from openmower_map.geometry import approach_obstacle, rasterize, validate_changed_geometry
from openmower_map.storage import MapStore, RevisionConflict, selected_dock


def area(identifier, kind, corners, **properties):
    return {'id': identifier, 'properties': {'type': kind, **properties},
            'outline': [{'x': x, 'y': y} for x, y in corners]}


def square(identifier, kind, x1, y1, x2, y2, **properties):
    return area(identifier, kind, [(x1, y1), (x2, y1), (x2, y2), (x1, y2)], **properties)


def cell(grid, x, y, resolution=0.1):
    return grid.cells[int((y - grid.y) / resolution), int((x - grid.x) / resolution)]


def test_legacy_defaults_and_durable_dock_selection(tmp_path):
    path = tmp_path / 'map.json'
    store = MapStore(path)
    document = {'schema_extension': [1, {'foo': True}],
                'areas': [square('a', 'mow', 0, 0, 6, 6, custom={'keep': [1, 2]})],
                'docking_stations': [
                    {'id': 'first', 'properties': {'active': False}, 'position': {'x': 1, 'y': 2}, 'heading': 0.1},
                    {'id': 'second', 'position': {'x': 2, 'y': 1}, 'heading': 0.2,
                     'approach_position': {'x': 2, 'y': 0}},
                ]}
    original = json.dumps(document, separators=(',', ':')).encode()
    path.write_bytes(original)
    found, revision = store.read()
    assert selected_dock(found)['id'] == 'first'
    found['selected_dock_id'] = 'second'
    new_revision = store.save(found, revision, validate_changed_geometry)
    assert new_revision != revision
    reopened, disk_revision = MapStore(path).read()
    assert disk_revision == new_revision
    assert reopened == {**document, 'selected_dock_id': 'second'}
    assert selected_dock(reopened)['id'] == 'second'
    assert (tmp_path / 'map.json.bak').read_bytes() == original
    assert (tmp_path / 'map.json.original').read_bytes() == original
    with pytest.raises(RevisionConflict):
        store.save(document, revision, validate_changed_geometry)
    assert store.save(reopened, new_revision, validate_changed_geometry) == new_revision


def test_corrupt_json_and_unimported_bag_are_preserved(tmp_path):
    path = tmp_path / 'map.json'
    bag = tmp_path / 'map.bag'
    bag.write_bytes(b'old')
    store = MapStore(path)
    with pytest.raises(ValueError, match='import the legacy map'):
        store.read()
    path.write_text('{broken')
    with pytest.raises(ValueError):
        store.read()
    assert path.read_text() == '{broken'
    assert bag.read_bytes() == b'old'
    path.write_text('{"areas": [], "docking_stations": []}')
    assert store.read()[0]['areas'] == []


def test_disconnected_lawns_holes_navigation_only_and_approach_overlay():
    lawn = square('lawn', 'mow', 0, 0, 5, 5)
    lawn['holes'] = [square('hole', 'obstacle', 1, 1, 2, 2)['outline']]
    document = {'areas': [lawn, square('strip', 'nav', 5, 2.45, 7, 2.55),
                          square('other', 'mow', 7, 0, 10, 5, mowable=False),
                          square('inactive', 'mow', 3, 5, 5, 7, active=False),
                          square('obstacle', 'obstacle', 8, 1, 9, 2)], 'docking_stations': []}
    overlay = approach_obstacle(3.0, 2.5, 0.0)
    grid = rasterize(document, resolution=0.1, overlay=overlay)
    assert overlay.is_valid and isinstance(overlay, Polygon)
    assert cell(grid, 1.55, 1.55) == 100
    assert cell(grid, 8.55, 1.55) == 100
    assert cell(grid, 3.55, 2.55) == 100
    assert cell(grid, 9.55, 4.55) == 0
    assert cell(grid, 4.55, 5.55) == 100
    assert cell(grid, 5.55, 2.55) == 100
    plain_grid = rasterize(document, resolution=0.1)
    assert cell(plain_grid, 3.55, 2.55) == 0


def test_invalid_new_ring_rejected_and_old_crossing_is_retained():
    malformed = area('bowtie', 'nav', [(0, 0), (3, 3), (0, 3), (3, 0)])
    document = {'areas': [malformed], 'docking_stations': []}
    with pytest.raises(ValueError, match='Self-intersection'):
        validate_changed_geometry(document, {'areas': []})
    grid = rasterize(document)
    assert grid.diagnostics and (grid.cells == 100).all()
    validate_changed_geometry(document, document)


def test_repository_sim_map_is_readable():
    fixture = Path(__file__).resolve().parents[4] / 'docker-simulation/data/ros/map.json'
    document, revision = MapStore(fixture).read()
    assert len(revision) == 64
    assert document['areas']
    grid = rasterize(document)
    assert (grid.cells == 0).any()
    assert len(grid.diagnostics) == 2


def test_import_embedded_legacy_message_definitions_once(tmp_path):
    pytest.importorskip('rosbags')
    from rosbags.rosbag1 import Writer
    from rosbags.typesys import Stores, get_typestore, get_types_from_msg

    from openmower_map.import_bag import import_map

    types = get_typestore(Stores.ROS1_NOETIC)
    area_type = 'mower_map/msg/MapArea'
    types.register(get_types_from_msg(
        'string name\ngeometry_msgs/Polygon area\ngeometry_msgs/Polygon[] obstacles\n', area_type))
    point32 = types.types['geometry_msgs/msg/Point32']
    polygon = types.types['geometry_msgs/msg/Polygon']
    lawn = polygon(points=[point32(0.0, 0.0, 0.0), point32(3.0, 0.0, 0.0), point32(0.0, 3.0, 0.0)])
    hole = polygon(points=[point32(0.1, 0.1, 0.0), point32(0.2, 0.1, 0.0), point32(0.1, 0.2, 0.0)])
    pose_type = 'geometry_msgs/msg/Pose'
    position = types.types['geometry_msgs/msg/Point'](1.0, 2.0, 0.0)
    rotation = types.types['geometry_msgs/msg/Quaternion'](0.0, 0.0, 0.0, 1.0)
    bag = tmp_path / 'map.bag'
    with Writer(bag) as writer:
        mowing = writer.add_connection('/mowing_areas', area_type, typestore=types)
        docking = writer.add_connection('docking_point', pose_type, typestore=types)
        writer.write(mowing, 100, types.serialize_ros1(types.types[area_type]('Lawn', lawn, [hole]), area_type))
        writer.write(docking, 200, types.serialize_ros1(types.types[pose_type](position, rotation), pose_type))
    old_bag = bag.read_bytes()
    imported_revision = import_map(tmp_path)
    store = MapStore(tmp_path / 'map.json')
    document, revision = store.read()
    assert revision == imported_revision == import_map(tmp_path)
    assert [a['properties']['type'] for a in document['areas']] == ['mow', 'obstacle']
    assert selected_dock(document)['position'] == {'x': 1.0, 'y': 2.0}
    assert bag.read_bytes() == old_bag
