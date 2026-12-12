"""Check physical travel from parked startup through dock return."""

import math
from types import SimpleNamespace

import pytest
from shapely.geometry import Polygon, box

from swept_footprint import blind_dock_sample, verify_physical_travel, verify_stationary_start


def test_stationary_start_accepts_pose_noise_and_wrapped_heading():
    """Allow sensor noise and equivalent headings across the angle boundary."""
    expected = (1.0, -2.0, math.pi - 0.02)
    verify_stationary_start([
        (*expected, False),
        (1.02, -2.02, -math.pi + 0.02, False),
        (*expected, False),
    ], expected)


@pytest.mark.parametrize(("sample", "error"), [
    ((0.03, 0.03, 0.0, False), "left the initial position"),
    ((0.0, 0.0, 0.08, False), "left the initial heading"),
    ((0.0, 0.0, 0.0, True), "had a spinning blade"),
])
def test_stationary_start_rejects_transient_activity(sample, error):
    """Catch brief movement or blade activity between stationary samples."""
    expected = (0.0, 0.0, 0.0)
    stopped = (*expected, False)
    with pytest.raises(AssertionError, match=f"Startup sample 1 {error}"):
        verify_stationary_start([stopped, sample, stopped], expected)


def test_stationary_start_requires_pose_evidence():
    """Reject startup with no measured chassis observations."""
    with pytest.raises(AssertionError, match="No physical pose history"):
        verify_stationary_start([], (0.0, 0.0, 0.0))


def dock_observation(phase, **changes):
    """Pair a mission phase with customizable hardware evidence at the same time."""
    header = SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=0))
    state = SimpleNamespace(header=header, state=phase)
    hardware = SimpleNamespace(header=header, online=True, blade_feedback_valid=True, blade_rpm=0, dock_contact=True)
    vars(hardware).update(changes)
    return state, hardware


@pytest.mark.parametrize("phase", ["Docked", "Undocking", "DockApproach", "DockSettle"])
def test_blind_dock_requires_current_stopped_blade_evidence(phase):
    """Limit direct docking travel to fresh observations of a stopped blade."""
    state, hardware = dock_observation(phase)
    assert blind_dock_sample(state, hardware, 1_000_000_000)
    assert not blind_dock_sample(state, hardware, 1_600_000_000)
    assert not blind_dock_sample(None, hardware, 1_000_000_000)
    assert not blind_dock_sample(state, None, 1_000_000_000)
    for invalid in ({"online": False}, {"blade_feedback_valid": False}):
        assert not blind_dock_sample(*dock_observation(phase, **invalid), 1_000_000_000)


@pytest.mark.parametrize("phase", ["Undocking", "DockApproach"])
def test_spinning_during_direct_travel_fails_even_on_lawn(phase):
    """Reject blade rotation during direct docking even inside a mowing area."""
    state, hardware = dock_observation(phase, dock_contact=False, blade_rpm=1200)
    with pytest.raises(AssertionError, match=f"Blade at 1200 RPM during {phase}"):
        blind_dock_sample(state, hardware, 1_000_000_000)


@pytest.mark.parametrize("phase", ["Transit", "DockTransit", "Cutting", "Paused", "Docked", "DockSettle"])
def test_transit_and_unconfirmed_contact_stay_on_map(phase):
    """Apply map bounds during ordinary transit and unverified dock contact."""
    assert not blind_dock_sample(*dock_observation(phase, dock_contact=False), 1_000_000_000)


def check_outing(samples, blind_dock, obstacles=Polygon()):
    """Sweep a small test chassis across a lawn with optional obstacles."""
    lawn = box(0.0, -1.0, 1.0, 1.0)
    footprint = list(box(-0.1, -0.1, 0.1, 0.1).exterior.coords)
    return verify_physical_travel(samples, lawn, lawn, obstacles, footprint, 0.05, blind_dock=blind_dock)


def test_blind_dock_crossing_keeps_handoff_and_obstacle_checks():
    """Check continuity and obstacle clearance when direct dock travel ends."""
    # Travel from outside the map, hand off at x=0.2, then cut on the lawn.
    samples = [(i * 0.05, 0.0, 0.0, i >= 7) for i in range(-2, 16)]
    blind = [x <= 0.2 for x, *_ in samples]
    metrics = check_outing(samples, blind)
    assert metrics["minimum_swept_chassis_to_drivable_edge_m"] > 0.09
    with pytest.raises(AssertionError, match="left the drivable map"):
        check_outing(samples, None)
    with pytest.raises(AssertionError, match="left the drivable map"):
        check_outing(samples, [x <= 0.1 for x, *_ in samples])
    with pytest.raises(AssertionError, match="obstacle clearance"):
        check_outing(samples, blind, box(-0.2, -0.01, -0.1, 0.01))
    with pytest.raises(AssertionError, match="Spinning blade"):
        check_outing([(*samples[0][:3], True), *samples[1:]], blind)
    with pytest.raises(AssertionError, match="jumped"):
        check_outing([(-0.3, 0.0, 0.0, False), *samples[1:]], blind)
