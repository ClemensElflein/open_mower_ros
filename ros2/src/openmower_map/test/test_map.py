import json
from pathlib import Path

import pytest
from shapely.geometry import Polygon

from openmower_map.geometry import approach_obstacle, rasterize, validate_changed_geometry
from openmower_map.storage import MapStore, RevisionConflict, selected_dock


def area(identifier, kind, corners, **properties):
    """Build a saved map area from a ring and its properties."""
    return {'id': identifier, 'properties': {'type': kind, **properties},
            'outline': [{'x': x, 'y': y} for x, y in corners]}


def square(identifier, kind, x1, y1, x2, y2, **properties):
    """Construct an axis-aligned test area from opposite corners."""
    return area(identifier, kind, [(x1, y1), (x2, y1), (x2, y2), (x1, y2)], **properties)


def cell(grid, x, y, resolution=0.1):
    """Look up a world coordinate in the occupancy grid."""
    return grid.cells[int((y - grid.y) / resolution), int((x - grid.x) / resolution)]


def test_first_dock_default_and_durable_dock_selection(tmp_path):
    """Check the default dock and retain an explicit choice after reopening."""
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


def test_missing_map_starts_empty_and_corrupt_json_is_preserved(tmp_path):
    """Start empty without a map and preserve unreadable data for recovery."""
    path = tmp_path / 'map.json'
    store = MapStore(path)
    assert store.read()[0]['areas'] == []
    path.write_text('{broken')
    with pytest.raises(ValueError):
        store.read()
    assert path.read_text() == '{broken'
    path.write_text('{"areas": [], "docking_stations": []}')
    assert store.read()[0]['areas'] == []


def test_disconnected_lawns_holes_navigation_only_and_approach_overlay():
    """Check separate lawns, exclusion holes and the optional dock approach corridor."""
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
    """Reject new self-intersections while allowing an unchanged imported ring."""
    malformed = area('bowtie', 'nav', [(0, 0), (3, 3), (0, 3), (3, 0)])
    document = {'areas': [malformed], 'docking_stations': []}
    with pytest.raises(ValueError, match='Self-intersection'):
        validate_changed_geometry(document, {'areas': []})
    grid = rasterize(document)
    assert grid.diagnostics and (grid.cells == 100).all()
    validate_changed_geometry(document, document)


def test_repository_sim_map_is_readable():
    """Load and rasterize the recorded simulator yard without diagnostics."""
    fixture = Path(__file__).resolve().parents[3] / 'test/maps/starter-garden/map.json'
    document, revision = MapStore(fixture).read()
    assert len(revision) == 64
    assert len(document['areas']) == 18
    grid = rasterize(document)
    assert (grid.cells == 0).any()
    assert not grid.diagnostics
