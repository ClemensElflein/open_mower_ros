import math
import time
from dataclasses import replace

import pytest
from shapely.geometry import Polygon

from openmower_coverage.geometry import Settings, authorize_area, stable_id, validate_path
from openmower_coverage.planners import PlanCanceled, plan_example, sample_line


#: Boundary of the ten-meter square test lawn.
OUTLINE = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]
#: Central exclusion that no cutting pass may cross.
HOLE = [(4.0, 4.0), (6.0, 4.0), (6.0, 6.0), (4.0, 6.0)]
#: Baseline linear plan shared by the geometry tests.
SETTINGS = Settings(0, 0.45, 0.4, 0.0, 0, 0, True, True, False, False, True, 0.0, 0.22, 0.38)


def outline(points):
    """Convert coordinate pairs to the saved map vertex format."""
    return [{'x': x, 'y': y} for x, y in points]


def samples(polyline):
    """Attach the outgoing yaw to each point and retain it at the endpoint."""
    headings = [math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in zip(polyline, polyline[1:])]
    return [(x, y, yaw) for (x, y), yaw in zip(polyline, headings + headings[-1:])]


def test_map_exclusion_cannot_be_omitted_from_the_request():
    """Reject plans that omit a saved exclusion or cross its clearance margin."""
    document = {'areas': [{'id': 'lawn', 'properties': {'type': 'mow'}, 'outline': outline(OUTLINE)},
                          {'id': 'hole', 'properties': {'type': 'obstacle'}, 'outline': outline(HOLE)}]}
    cut, drive, holes = authorize_area(document, 'lawn', OUTLINE, [])
    assert len(holes) == 1 and cut.area == drive.area == 96.0
    with pytest.raises(ValueError, match='swept clearance'):
        validate_path([(2.0, 5.0, 0.0), (8.0, 5.0, 0.0)], cut, SETTINGS.clearance, 1, SETTINGS)
    with pytest.raises(ValueError, match='differs'):
        authorize_area(document, 'lawn', [(x + 1, y) for x, y in OUTLINE], [])


def test_example_clips_rotate_and_spacing_and_keeps_stable_samples():
    """Check spacing, rotation, repeatable samples and cancellation around a hole."""
    args = (OUTLINE, [HOLE], SETTINGS, lambda: False, time.monotonic() + 10)
    plan = plan_example(*args)
    assert len(plan) > 10
    assert stable_id(plan_example(*args)) == stable_id(plan)
    cut = Polygon(OUTLINE, [HOLE])
    for path, is_outline in plan:
        assert not is_outline
        validate_path(samples(sample_line(path)), cut, SETTINGS.clearance, 1, SETTINGS)
    with pytest.raises(PlanCanceled):
        plan_example(OUTLINE, [], SETTINGS, lambda: True, time.monotonic() + 10)
    with pytest.raises(ValueError, match='supports linear'):
        plan_example(OUTLINE, [], replace(SETTINGS, fill_type=1), lambda: False, time.monotonic() + 10)


def test_clearance_direction_and_turning_requirements_are_independent():
    """Exercise footprint, heading and pivot constraints separately."""
    cut = Polygon(OUTLINE, [HOLE])
    close_to_wall = [(0.3, 1.0, math.pi / 2), (0.3, 3.0, math.pi / 2)]
    with pytest.raises(ValueError, match='swept clearance'):
        validate_path(close_to_wall, cut, SETTINGS.clearance, 1, SETTINGS)
    with pytest.raises(ValueError, match='prohibited driving direction'):
        validate_path(close_to_wall, cut, SETTINGS.clearance, -1, SETTINGS)
    corner = samples([(1, 1), (2, 1), (2, 2)])
    with pytest.raises(ValueError, match='unsupported turn'):
        validate_path(corner, cut, SETTINGS.clearance, 1, replace(SETTINGS, pivot=False))
    validate_path(corner, cut, SETTINGS.clearance, 1, SETTINGS)


@pytest.mark.parametrize('steps', [12, 32, 180])
def test_minimum_radius_is_independent_of_sample_density(steps):
    """Apply the same turn radius limit to coarse and dense samples."""
    settings = replace(SETTINGS, min_turn_radius=2.0, pivot=False)
    for radius in (0.2, 2.0, 3.0):
        arc = []
        for i in range(steps + 1):
            angle = math.pi * i / (2 * steps)
            arc.append((4 + radius * math.cos(angle), 4 + radius * math.sin(angle), angle + math.pi / 2))
        if radius < settings.min_turn_radius:
            with pytest.raises(ValueError, match='unsupported turn'):
                validate_path(arc, Polygon(OUTLINE), settings.clearance, 1, settings)
        else:
            validate_path(arc, Polygon(OUTLINE), settings.clearance, 1, settings)


def test_cut_footprint_reserves_configured_tracking_excursion():
    """Include lateral tracking error when checking the full cutting width."""
    settings = replace(SETTINGS, clearance_radius=0.4, cut_width=1.0, tracking_margin=0.25)
    assert settings.clearance == 0.75
    with pytest.raises(ValueError, match='swept clearance'):
        validate_path([(1.0, 0.65, 0.0), (3.0, 0.65, 0.0)], Polygon(OUTLINE), settings.clearance, 1, settings)
