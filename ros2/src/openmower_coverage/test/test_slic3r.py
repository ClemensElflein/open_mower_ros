import os
import time
from dataclasses import replace

import pytest
from shapely.geometry import LineString, Polygon

from openmower_coverage.geometry import validate_path
from openmower_coverage.planners import plan_slic3r, sample_line, split_at_sharp_turns
from test_coverage import HOLE, OUTLINE, SETTINGS, samples


@pytest.mark.parametrize('fill_type', [0, 1])
def test_pinned_slic3r_fills_and_separates_outline_loops(fill_type):
    """Require repeatable fills and separate paths for independent outlines."""
    worker = os.environ.get('OPENMOWER_SLIC3R_WORKER')
    if not worker:
        pytest.skip('set OPENMOWER_SLIC3R_WORKER to a built slic3r_paths executable')
    settings = replace(SETTINGS, fill_type=fill_type, outline_count=2, overlap_count=1,
                       skip_area=False, skip_holes=False)
    args = (worker, OUTLINE, [HOLE], settings, lambda: False, time.monotonic() + 10)
    plan = plan_slic3r(*args)
    assert len(plan) > 5
    assert plan[0][1] and plan[1][1]
    assert plan[0][0][0] == plan[0][0][-1]
    assert plan[1][0][0] == plan[1][0][-1]
    assert any(not is_outline for _, is_outline in plan)
    assert plan_slic3r(*args) == plan
    for path, _ in plan:
        validate_path(samples(sample_line(path)), Polygon(OUTLINE, [HOLE]), settings.clearance, 1, settings)


def test_outline_range_keeps_the_footprint_inside_the_authorized_boundary():
    """Check swept clearance at the limits of the outline settings."""
    settings = replace(SETTINGS, outer_offset=-1.0, outline_count=255, overlap_count=255,
                       skip_fill=True, skip_area=False, skip_holes=False)
    settings.validate()
    worker = os.environ.get('OPENMOWER_SLIC3R_WORKER')
    if not worker:
        pytest.skip('set OPENMOWER_SLIC3R_WORKER to a built slic3r_paths executable')
    plan = plan_slic3r(worker, OUTLINE, [HOLE], settings, lambda: False, time.monotonic() + 8.0)
    area = Polygon(OUTLINE, [HOLE])
    assert plan and all(is_outline for _, is_outline in plan)
    for path, _ in plan:
        line = LineString(path)
        assert area.covers(line)
        assert line.distance(area.boundary) >= settings.clearance - 1e-5


def test_sharp_outline_corners_preserve_the_vertex_while_rounded_corners_stay_continuous():
    """Split sharp turns at their shared vertex and preserve smooth turns."""
    source = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.99, 1.025), (0.97, 1.05), (0.94, 1.075)]
    legs = list(split_at_sharp_turns(source))
    assert legs == [source[:2], source[1:]]
    assert legs[0][-1] == legs[1][0]
    assert sample_line(legs[0])[-1] == sample_line(legs[1])[0]
