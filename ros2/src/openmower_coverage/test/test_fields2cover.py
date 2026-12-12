"""Synthetic qualification for the opt-in Fields2Cover linear-fill domain."""

from dataclasses import replace
import math
import os
from statistics import median
import time

import pytest
from shapely.geometry import LineString, Polygon
from shapely.ops import unary_union

from openmower_coverage.fields2cover import plan_fields2cover
from openmower_coverage.geometry import Settings, stable_id, validate_path
from openmower_coverage.planners import PlanCanceled, plan_slic3r, prepare_area, sample_line


#: Reference mower dimensions and linear fill settings.
STOCK = Settings(0, 0.35, 0.18, 0., 0, 0, True, True, False, False, True, 0., 0.22, 0.38)
#: Named lawn geometries and mower settings for planner comparisons.
PROFILES = (
    pytest.param('stock-like', STOCK,
                 [(0, 0), (12, 0), (12, 8), (0, 8)],
                 [[(4, 2), (6, 2), (6, 5), (4, 5)]], id='stock-with-hole'),
    pytest.param('custom-wide', replace(STOCK, angle=-0.42, spacing=0.24, cut_width=0.30, clearance_radius=0.55),
                 [(0, 0), (5, 0), (5, 2.5), (8, 2.5), (8, 0), (13, 0), (13, 6),
                  (8, 6), (8, 3.5), (5, 3.5), (5, 6), (0, 6)],
                 [[(2.5, 5.0), (3.3, 5.0), (3.3, 6.5), (2.5, 6.5)]], id='wide-custom-two-islands'),
)


def worker(variable):
    """Get the installed planner executable or skip the optional integration test."""
    path = os.environ.get(variable)
    if path is None:
        pytest.skip(f'{variable} needs the built planner worker')
    return path


def measure(planner, executable, outline, holes, settings):
    """Measure clearance, swath overlap and coverage from the returned paths."""
    cut_area = Polygon(outline).difference(unary_union([Polygon(hole) for hole in holes]))
    eligible = prepare_area(outline, holes, settings.clearance).buffer(settings.cut_width / 2).intersection(cut_area)
    timings = []
    digests = []
    for _ in range(3):
        start = time.perf_counter()
        plan = planner(executable, outline, holes, settings, lambda: False, time.monotonic() + 10)
        samples = [sample_line(points) for points, _ in plan]
        timings.append(time.perf_counter() - start)
        digests.append(stable_id(samples))
    assert len(set(digests)) == 1
    assert len(samples) >= 10 and all(not is_outline for _, is_outline in plan)
    lines = []
    for points in samples:
        headings = [math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in zip(points, points[1:])]
        poses = [(x, y, yaw) for (x, y), yaw in zip(points, headings + headings[-1:])]
        for heading in headings:
            assert abs(math.remainder(heading - settings.angle, math.pi)) <= 1e-4
        validate_path(poses, cut_area, settings.clearance, 1, settings)
        lines.append(LineString(points))
    strips = [line.buffer(settings.cut_width / 2).intersection(cut_area) for line in lines]
    envelope = unary_union(strips)
    total_strips = sum(strip.area for strip in strips)
    return {
        'segments': len(lines),
        'clearance_m': round(min(line.distance(cut_area.boundary) for line in lines), 4),
        'total_cut_pct': round(envelope.area / cut_area.area * 100, 2),
        'eligible_cut_pct': round(envelope.intersection(eligible).area / eligible.area * 100, 2),
        'overlap_pct': round((total_strips - envelope.area) / total_strips * 100, 2),
        'planner_ms': round(median(timings) * 1000, 2),
    }


@pytest.mark.parametrize('name,settings,outline,holes', PROFILES)
def test_linear_fields2cover_profile(name, settings, outline, holes):
    """Assess each linear plan and compare with Slic3r when available."""
    result = measure(plan_fields2cover, worker('OPENMOWER_FIELDS2COVER_WORKER'), outline, holes, settings)
    assert result['eligible_cut_pct'] >= 95.0
    print(f'{name} Fields2Cover {result}')
    slic3r_worker = os.environ.get('OPENMOWER_SLIC3R_WORKER')
    if slic3r_worker:
        baseline = measure(plan_slic3r, slic3r_worker, outline, holes, settings)
        print(f'{name} Slic3r {baseline}')
        assert result['eligible_cut_pct'] >= baseline['eligible_cut_pct'] - 2.0
        assert result['overlap_pct'] <= baseline['overlap_pct'] + 2.0


def test_unsupported_profiles_and_cancellation():
    """Check profile rejection, cancellation and timeout handling in the worker."""
    executable = worker('OPENMOWER_FIELDS2COVER_WORKER')
    outline = [(0, 0), (10, 0), (10, 8), (0, 8)]
    for settings, reason in (
        (replace(STOCK, fill_type=1), 'linear fill only'),
        (replace(STOCK, outline_count=1, skip_area=False), 'outlines disabled'),
        (replace(STOCK, pivot=False, min_turn_radius=0.55), 'minimum turn radius'),
        (replace(STOCK, min_turn_radius=0.55), 'minimum turn radius'),
        (replace(STOCK, spacing=0.27), 'spacing exceeds cut width'),
    ):
        with pytest.raises(ValueError, match=reason):
            plan_fields2cover(executable, outline, [], settings, lambda: False, time.monotonic() + 10)
    with pytest.raises(PlanCanceled):
        plan_fields2cover(executable, outline, [], STOCK, lambda: True, time.monotonic() + 10)
    with pytest.raises(TimeoutError):
        plan_fields2cover(executable, outline, [], STOCK, lambda: False, time.monotonic() - 1)
