"""Exercise the mission report's geometry and handling of incomplete evidence."""

import math

import pytest
from shapely.geometry import Point, box

from mission_path_report import PoseSample, buffered_swath, field_geometry, measured_paths, write_path_report


def rectangle(xmin, ymin, xmax, ymax):
    """Build a four-vertex map ring from rectangle bounds."""
    return [{"x": x, "y": y} for x, y in ((xmin, ymin), (xmax, ymin), (xmax, ymax), (xmin, ymax))]


def area(identifier, kind, bounds, *, holes=(), **properties):
    """Create a test area with optional cutouts and map properties."""
    return {"id": identifier, "properties": {"type": kind, **properties}, "outline": rectangle(*bounds),
            "holes": [rectangle(*hole) for hole in holes]}


def test_swath_stays_inside_mowable_lawn_and_out_of_holes():
    """Clip deck coverage to the lawn and exclude its holes."""
    field = {
        "areas": [
            area("lawn", "mow", (0, 0, 2, 1), holes=[(0.7, 0.4, 0.9, 0.6)]),
            area("bed", "obstacle", (1.3, 0.4, 1.5, 0.6)),
            area("removed-bed", "obstacle", (1.7, 0.4, 1.9, 0.6), active=False),
            area("uncut", "mow", (2, 0, 4, 1), mowable=False),
        ],
    }
    lawn = field_geometry(field).lawn
    cutting = [[(-0.2, 0.5), (2.2, 0.5)]]
    swath = buffered_swath(cutting, lawn, 0.3)
    assert lawn.area == pytest.approx(1.92)
    assert swath.area == pytest.approx(0.52)
    assert lawn.covers(swath)
    assert not swath.covers(Point(0.8, 0.5))
    assert not swath.covers(Point(1.4, 0.5))
    assert swath.covers(Point(1.8, 0.5))


def test_obstacle_cutouts_can_allow_access_but_are_excluded_from_cutting():
    """Permit travel through an access cutout without counting it as lawn."""
    field = {
        "areas": [
            area("lawn", "mow", (0, 0, 4, 2)),
            area("access", "nav", (0, 0, 4, 2), holes=[(0.2, 0.8, 0.8, 1.2)]),
            area("uncut", "mow", (1, 0, 2, 2), holes=[(1.2, 0.8, 1.6, 1.2)], mowable=False),
            area("obstacle", "obstacle", (2, 0.6, 3, 1.4), holes=[(2.3, 0.8, 2.7, 1.2)]),
        ],
    }
    geometry = field_geometry(field)
    swath = buffered_swath([[(-0.2, 1), (4.2, 1)]], geometry.lawn, 0.2)
    assert geometry.lawn.area == pytest.approx(6.8)
    assert swath.area == pytest.approx(0.40)
    assert not geometry.access.covers(Point(0.5, 1))
    assert not swath.covers(Point(0.5, 1))
    assert not swath.covers(Point(1.4, 1))
    assert not swath.covers(Point(2.1, 1))
    cutout = Point(2.5, 1)
    assert geometry.access.covers(cutout)
    assert geometry.cut_exclusions.covers(cutout)
    assert not swath.covers(cutout)


@pytest.mark.parametrize("resumption", [
    PoseSample(40_000_000, 0.05, 0.0, True, "after restart"),
    PoseSample(120_000_001, 0.05, 0.0, True, "before restart"),
    PoseSample(20_000_000, 0.05, 0.0, True, "before restart"),
    PoseSample(40_000_000, 0.20, 0.0, True, "before restart"),
    PoseSample(40_000_000, math.nan, 0.0, True, "before restart"),
])
def test_disjoint_or_missing_poses_do_not_credit_an_interval(resumption):
    """Prevent a missing or discontinuous pose from creating a cut strip."""
    paths, isolated = measured_paths([
        PoseSample(20_000_000, 0.0, 0.0, True, "before restart"), resumption,
    ])
    assert not any(paths.values())
    assert isolated[0] == (0.0, 0.0)
    assert len(isolated) == (2 if math.isfinite(resumption.x) else 1)


def test_blade_transition_or_missing_state_gets_unknown_travel():
    """Mark intervals with inconsistent endpoint feedback as unknown."""
    states = [False, False, None, True, True, False]
    positions = [(i * 0.02, 0.0) for i in range(len(states))]
    paths, isolated = measured_paths([
        PoseSample(i * 20_000_000, *position, state)
        for i, (position, state) in enumerate(zip(positions, states))
    ])
    assert paths[False] == [positions[:2]]
    assert paths[True] == [positions[3:5]]
    assert paths[None] == [positions[1:4], positions[4:]]
    assert not isolated


def test_png_quantifies_unique_cut_and_its_overlap_with_plan_and_target(tmp_path):
    """Check the rendered plot and unique overlap with the plan and target."""
    field = {"areas": [area("lawn", "mow", (0, 0, 2, 1))]}
    path = [(0.25 + 0.05 * i, 0.5) for i in range(6)]
    samples = [PoseSample(i * 20_000_000, *p, True, session)
               for session, route in enumerate((path, path[::-1])) for i, p in enumerate(route)]
    plan = {"segments": [{"kind": "cut", "points": path},
                         {"kind": "cut", "points": [(x, 0.8) for x, _ in path]}]}
    image = tmp_path / "mowing-path.png"
    totals = write_path_report(image, field=field, plan=plan, samples=samples, tool_width_m=0.20,
                               target=box(0.3, 0.42, 0.45, 0.58), scenario="Unit fixture", outcome="Complete",
                               target_required_percent=95.0)
    assert totals["cutting_travel_m"] == pytest.approx(0.50)
    assert totals["saved_lawn_area_m2"] == pytest.approx(2.0)
    assert totals["observed_cut_area_m2"] == pytest.approx(0.25 * 0.2 + math.pi * 0.1 ** 2, abs=0.0001)
    assert totals["observed_lawn_coverage_fraction"] == pytest.approx(totals["observed_cut_area_m2"] / 2.0)
    assert totals["observed_planned_cut_area_m2"] == pytest.approx(totals["observed_cut_area_m2"])
    assert totals["planned_cut_attained_percent"] == pytest.approx(50.0)
    assert totals["observed_target_cut_area_m2"] == pytest.approx(0.15 * 0.16)
    assert totals["target_cut_percent"] == pytest.approx(100.0)
    assert totals["target_required_percent"] == 95.0
    assert image.read_bytes().startswith(b"\x89PNG\r\n\x1a\n")


@pytest.mark.parametrize(("samples", "expected"), [
    ([], None),
    ([PoseSample(0, 0, 0, None), PoseSample(20_000_000, 0.05, 0, None)], None),
    ([PoseSample(0, 0, 0, False), PoseSample(20_000_000, 0.05, 0, False)], 0.0),
])
def test_missing_cut_evidence_is_distinct_from_zero_coverage(tmp_path, samples, expected):
    """Distinguish an observed zero cut from a lack of measurements."""
    totals = write_path_report(
        tmp_path / "mowing-path.png",
        field={"areas": [area("lawn", "mow", (0, 0, 2, 1))]},
        plan=None, samples=samples, tool_width_m=0.2, scenario="Unit fixture", outcome="Incomplete",
    )
    assert totals["observed_cut_area_m2"] == expected
    assert totals["observed_lawn_coverage_percent"] == expected
    assert totals["planned_cut_attained_percent"] is None


def test_report_can_render_a_run_that_produced_no_telemetry(tmp_path):
    """Require a readable report even when no samples were recorded."""
    output = tmp_path / "mowing-path.png"
    totals = write_path_report(output, field=None, plan=None, samples=[], tool_width_m=None,
                               scenario="Unit fixture", outcome="Failed", evidence_status="Telemetry unavailable")
    assert totals["saved_lawn_area_m2"] is None
    assert totals["observed_lawn_coverage_percent"] is None
    assert output.read_bytes().startswith(b"\x89PNG\r\n\x1a\n")
