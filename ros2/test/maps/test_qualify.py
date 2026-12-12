"""Checks for saved-map discovery and independent qualification guards."""

import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path as RosPath
from openmower_interfaces.action import PlanCoverage
from openmower_interfaces.msg import CoverageSegment
import pytest
from shapely.geometry import Polygon, box

from qualify import (discover_maps, expected_outcomes, main, make_goal, measure_plan, record_planned_coverage,
                     rejection_kind, stock_settings, validate_grid)


def area(points, **properties):
    """Build a mowing area with optional per-area planner overrides."""
    return {'id': 'lawn', 'outline': [{'x': x, 'y': y} for x, y in points],
            'properties': {'type': 'mow', **properties}}


def test_discovery_uses_named_map_folders_and_ignores_non_maps(tmp_path):
    """Select only immediate yard directories that contain a map file."""
    for name in ('second', 'first', 'unrelated'):
        (tmp_path / name).mkdir()
    for relative in ('first/map.json', 'second/map.json', 'unrelated/custom.json', 'map.json'):
        (tmp_path / relative).write_text('{}')
    assert discover_maps(tmp_path) == [tmp_path / 'first/map.json', tmp_path / 'second/map.json']


def test_repeated_corpus_qualification_releases_its_ros_actions(tmp_path):
    """Run the corpus twice to detect leaked action servers or changed results."""
    maps = tmp_path / 'maps'
    output = tmp_path / 'results'
    qualifier = Path(__file__).with_name('qualify.py')
    for name in ('first', 'second'):
        shutil.copytree(qualifier.parent / 'starter-garden', maps / name)
    result = subprocess.run(
        [sys.executable, str(qualifier), '--maps', str(maps), '--artifacts', str(output)],
        env={**os.environ, 'ROS_DOMAIN_ID': '73', 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST'},
        capture_output=True, text=True, timeout=60,
    )
    logs = result.stdout + result.stderr
    assert result.returncode == 0, logs
    assert 'Failed to remove timer jump callback' not in logs, logs
    plans = []
    for name in ('first', 'second'):
        report = json.loads((output / name / 'coverage-plan.json').read_bytes())
        assert not report['errors']
        plans.append([area['plan_id'] for area in report['areas'] if area['outcome'] == 'planned'])
    assert len(plans[0]) == 6 and plans[0] == plans[1]


def test_unencodable_input_keeps_reports_for_every_map(tmp_path, monkeypatch):
    """Retain per-yard reports when a map or metadata file cannot be encoded."""
    maps = tmp_path / 'maps'
    results = tmp_path / 'results'
    for name, value in [('overflow', '1e309'), ('surrogate', r'"\ud800"'), ('metadata', '"valid"')]:
        directory = maps / name
        directory.mkdir(parents=True)
        document = {'areas': [area([(0, 0), (3, 0), (0, 3)], name='placeholder')], 'docking_stations': []}
        raw = json.dumps(document).replace('"placeholder"', value).encode()
        (directory / 'map.json').write_bytes(raw)
        if name == 'metadata':
            digest = hashlib.sha256(raw).hexdigest()
            (directory / 'expectations.json').write_text(f'{{"sha256":"{digest}","source":1e309}}')
    monkeypatch.setattr(sys, 'argv', ['qualify', '--maps', str(maps), '--artifacts', str(results)])
    assert main() == 1
    for name in ('overflow', 'surrogate', 'metadata'):
        report = json.loads((results / name / 'coverage-plan.json').read_bytes())
        assert report['errors'] and (results / name / 'coverage-plan.png').is_file()


def test_expected_diagnostics_cannot_apply_to_different_source_bytes(tmp_path):
    """Reject expectations whose source hash differs from the current map."""
    path = tmp_path / 'map.json'
    assert not expected_outcomes(path, 'actual')
    path.with_name('expectations.json').write_text(json.dumps({'sha256': 'other'}))
    with pytest.raises(ValueError, match='pinned to different map bytes'):
        expected_outcomes(path, 'actual')


@pytest.mark.parametrize('floor', ['-1', '101', '1e309', 'null', 'true', '"45"'])
def test_optional_coverage_floor_must_be_a_finite_percentage(tmp_path, floor):
    """Reject invalid percentages before comparing the planned coverage."""
    path = tmp_path / 'map.json'
    path.with_name('expectations.json').write_text(
        '{"sha256":"actual","minimum_planned_cut_percent_of_mowable_union":' + floor + '}',
    )
    with pytest.raises(ValueError, match='must be a finite number between 0 and 100'):
        expected_outcomes(path, 'actual')


def test_coverage_floor_rejects_a_shortened_plan_that_passes_clearance():
    """Reject a shortened plan even if every remaining path clears the boundary."""
    lawn = box(0.0, 0.0, 2.0, 2.0)
    poses = [PoseStamped(), PoseStamped()]
    for pose, x in zip(poses, (0.8, 1.2), strict=True):
        pose.pose.position.x, pose.pose.position.y = x, 1.0
    result = PlanCoverage.Result(
        provider='slic3r', provider_version='test', plan_id='plan:shortened',
        segments=[CoverageSegment(kind=CoverageSegment.CUT, path=RosPath(poses=poses))],
    )
    goal = PlanCoverage.Goal(clearance_radius=0.38, tracking_margin=0.13, cut_width=0.22)
    _, swath, _ = measure_plan(result, lawn, lawn, goal)
    report = {'minimum_planned_cut_percent_of_mowable_union': 45, 'errors': []}
    record_planned_coverage(report, lawn, [swath] * 20 + [box(3.0, 3.0, 4.0, 4.0)])
    assert report['planned_cut_swath_union_m2'] == pytest.approx(swath.area)
    assert report['planned_cut_percent_of_mowable_union'] == pytest.approx(100.0 * swath.area / lawn.area)
    assert report['errors'] == ['Planned cut coverage of the saved mowable union is '
                                f'{100.0 * swath.area / lawn.area:.2f}% with a minimum requirement of 45%']


def test_goal_inherits_map_defaults_and_uses_the_wire_outline_heading(tmp_path):
    """Match mission defaults and derive heading from the transmitted outline."""
    lawn = area([(0, 0), (2.00000002, 0), (3, 1), (0, 1)],
                outline_count=-1, outline_overlap_count=-1, outline_offset=None)
    stock = stock_settings(tmp_path)
    goal, effective = make_goal(lawn, {'areas': [lawn]}, 'revision', stock)
    assert (goal.outline_count, goal.outline_overlap_count, goal.outer_offset) == (
        stock['outline_count'], stock['outline_overlap_count'], stock['outer_offset'],
    )
    assert goal.outline.points[1].x == 2.0
    assert goal.angle == pytest.approx(stock['angle'] + math.atan2(1, 3))
    assert effective['clearance_radius'] == pytest.approx(math.hypot(0.30, 0.22))


def test_heading_uses_the_missions_float32_displacements(tmp_path):
    """Compute displacements at the same precision as the mission node."""
    lawn = area([(-1.2, 0), (0.8, 0), (-1.2, 3)])
    goal, _ = make_goal(lawn, {'areas': [lawn]}, 'revision', stock_settings(tmp_path))
    assert goal.angle == pytest.approx(math.pi / 2)


def test_independent_raster_check_rejects_free_cells_across_the_boundary():
    """Reject free grid cells that extend outside the saved drive area."""
    grid = OccupancyGrid()
    grid.header.frame_id = 'map'
    grid.info.width, grid.info.height, grid.info.resolution = 3, 2, 0.05
    grid.info.origin.orientation.w = 1.0
    grid.data = [0, 0, 100, 0, 0, 100]
    drivable = box(0.0, 0.0, 0.1, 0.1)
    _, _, stats = validate_grid(grid, drivable)
    assert stats['free_cells'] == 4
    grid.data[2] = 0
    with pytest.raises(ValueError, match='outside the saved drivable geometry'):
        validate_grid(grid, drivable)


def test_raster_cannot_hide_a_separate_lawn_inside_or_outside_its_bounds():
    """Detect omitted lawn islands both inside and outside the supplied grid."""
    grid = OccupancyGrid()
    grid.header.frame_id = 'map'
    grid.info.width, grid.info.height, grid.info.resolution = 10, 4, 0.05
    grid.info.origin.orientation.w = 1.0
    grid.data = ([0] * 8 + [100, 100]) * 4
    large = box(0.0, 0.0, 0.4, 0.2)
    small = box(0.45, 0.0, 0.5, 0.05)
    with pytest.raises(ValueError, match='marks fully drivable cells as occupied'):
        validate_grid(grid, large.union(small))
    with pytest.raises(ValueError, match='extent omits saved drivable geometry'):
        validate_grid(grid, large.union(box(1.0, 0.0, 1.1, 0.1)))


def test_denials_identify_invalid_sources_and_verify_the_claimed_clearance():
    """Distinguish malformed geometry from a justified lack of physical clearance."""
    goal = PlanCoverage.Goal(clearance_radius=0.38, tracking_margin=0.13, cut_width=0.22)
    bow_tie = [(0, 0), (1, 1), (0, 1), (1, 0)]
    reason = 'coverage outline: Self-intersection[0.5 0.5]'
    assert rejection_kind(reason, area(bow_tie), Polygon(), goal) == 'invalid_outline'
    narrow = [(0, 0), (0.8, 0), (0.8, 4), (0, 4)]
    reason = 'area is too narrow for the mower clearance'
    assert rejection_kind(reason, area(narrow), Polygon(narrow), goal) == 'too_narrow'
    viable = [(0, 0), (2, 0), (2, 4), (0, 4)]
    assert rejection_kind(reason, area(viable), Polygon(viable), goal) == 'planner_error'
