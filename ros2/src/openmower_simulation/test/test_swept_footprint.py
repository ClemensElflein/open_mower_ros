"""Check startup pose and blade evidence before mowing authorization."""

import math

import pytest

from swept_footprint import verify_stationary_start


def test_stationary_start_accepts_pose_noise_and_wrapped_heading():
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
    expected = (0.0, 0.0, 0.0)
    stopped = (*expected, False)
    with pytest.raises(AssertionError, match=f"Startup sample 1 {error}"):
        verify_stationary_start([stopped, sample, stopped], expected)


def test_stationary_start_requires_pose_evidence():
    with pytest.raises(AssertionError, match="No physical pose history"):
        verify_stationary_start([], (0.0, 0.0, 0.0))
