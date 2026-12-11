"""Verify that mission reports use only recorded evidence for the selected outing."""

import json
import math

from nav_msgs.msg import Odometry
from openmower_interfaces.msg import HardwareStatus, MissionState
import pytest

import report_mission
from report_mission import (
    HARDWARE, ODOM, PLAN, STATE, TRANSITIONS, MissionWindow, measured_poses, mission_window, write_mission_report,
)


def stamped(message, ms):
    message.header.stamp.sec, remainder = divmod(ms, 1000)
    message.header.stamp.nanosec = remainder * 1_000_000
    return message


def event(ms, revision, reason, *, session="mission", job="ci-job", outing=1, request=""):
    return stamped(MissionState(
        session_id=session, revision=revision, reason_code=reason, job_id=job,
        outing_job_id=job, outing_sequence=outing, request_id=request,
    ), ms)


def pose(ms, x):
    message = Odometry()
    message.pose.pose.position.x = x
    return stamped(message, ms)


def hardware(ms, rpm, session="hardware-a"):
    return stamped(HardwareStatus(session_id=session, online=True, blade_feedback_valid=True, blade_rpm=rpm), ms)


def test_authorized_outing_ends_at_its_first_verified_dock():
    transitions = [
        event(980, 1, "JOB_VERIFIED_COMPLETE", job="previous-job"),
        event(1000, 2, "MOWING_AUTHORIZED", request="ci-start"),
        event(1100, 3, "JOB_VERIFIED_COMPLETE"),
        event(1150, 4, "DOCK_CONTACT"),
        event(1200, 5, "DOCK_CHARGING_CONFIRMED", job="", outing=0),
        event(1300, 6, "DOCK_CONTACT_LOST", job="", outing=0),
    ]
    window = mission_window([], transitions, [])
    assert (window.job_id, window.start, window.completed, window.docked) == (
        "ci-job", 1_000_000_000, 1_100_000_000, 1_200_000_000,
    )
    poses, _ = measured_poses(
        {STATE: [], TRANSITIONS: transitions, HARDWARE: [],
         ODOM: [pose(980, 0.0), pose(1000, 0.01), pose(1200, 0.02), pose(1220, 0.6)]},
        window, 1200,
    )
    assert [sample.x for sample in poses] == [0.01, 0.02]

    unrelated = event(1170, 5, "NODE_READY", session="other-session", job="", outing=0)
    window = mission_window([], [*transitions, unrelated], [])
    assert window.completed == 1_100_000_000
    assert window.docked is None


def test_repeated_state_snapshots_cannot_supply_exact_boundaries():
    snapshots = [
        event(1000, 1, "MOWING_AUTHORIZED", request="ci-start"),
        event(1100, 2, "JOB_VERIFIED_COMPLETE"),
        event(1150, 3, "DOCK_CONTACT"),
        event(1190, 3, "DOCK_CONTACT"),
        event(1250, 4, "DOCK_CHARGING_CONFIRMED", job="", outing=0),
    ]
    window = mission_window(snapshots, [], [])
    assert window.authorized_start is None
    assert window.completed is None
    assert window.docked is None
    assert window.end == 1_190_000_000


def test_cutting_requires_fresh_finite_feedback_for_the_whole_pose_interval():
    states = [event(1000, 1, "MOWING_AUTHORIZED", request="ci-start")]
    rpm_reports = [
        hardware(1000, -1600.0),
        hardware(1020, -1600.0),
        hardware(1040, math.nan),  # Between two odometry messages.
        hardware(1060, -1600.0),
        hardware(1080, 550.0),
        hardware(1100, 0.0),
        hardware(1120, 1600.0, session="hardware-b"),
    ]
    poses = [pose(ms, index * 0.01) for index, ms in enumerate((1000, 1020, 1060, 1080, 1100, 1120, 1660))]
    samples, missing = measured_poses(
        {STATE: states, TRANSITIONS: [], ODOM: poses, HARDWARE: rpm_reports},
        MissionWindow(job_id="ci-job"), 1200,
    )
    assert [sample.blade_cutting for sample in samples] == [True, True, None, None, False, True, None]
    assert samples[4].session != samples[5].session
    assert missing == 2


def test_report_preserves_unknown_outcome_when_only_a_clearance_artifact_exists(tmp_path):
    (tmp_path / "measured-clearance.json").write_text("{}\n")
    (tmp_path / "coverage-target.json").write_text('{"bounds_m": [0, 0, 1, 1], "minimum_coverage_percent": 95}')
    output = tmp_path / "report"
    metrics = write_mission_report(tmp_path, scenario="Startup failure", outcome=None, output_dir=output)
    assert metrics["outcome"] == "Outcome unknown"
    assert metrics["evidence_status"] == "missing"
    assert metrics["captured_from_start"] is False
    assert metrics["observed_cut_area_m2"] is None
    assert metrics["target_required_percent"] == 95.0
    assert json.loads((output / "mowing-coverage.json").read_text()) == metrics
    assert (output / "mowing-path.png").is_file()


@pytest.mark.parametrize(("prior_outcome", "capture_start", "expected"), [
    ("Mission completed", False, "Outcome unknown"),
    (None, True, "Mission completed"),
    ("Incomplete run", True, "Incomplete run"),
])
def test_replay_assesses_outcome_from_retained_transitions(tmp_path, monkeypatch, prior_outcome, capture_start, expected):
    if prior_outcome is not None:
        (tmp_path / "mowing-coverage.json").write_text(json.dumps({"outcome": prior_outcome}))
    transitions = [
        event(1100, 2, "JOB_VERIFIED_COMPLETE"),
        event(1200, 3, "DOCK_CHARGING_CONFIRMED", job="", outing=0),
    ]
    poses = [pose(1100, 0.02), pose(1200, 0.04)]
    if capture_start:
        transitions.insert(0, event(1000, 1, "MOWING_AUTHORIZED", request="ci-start"))
        poses.insert(0, pose(1000, 0.0))
    messages = {STATE: [], TRANSITIONS: transitions, ODOM: poses, HARDWARE: [], PLAN: []}
    monkeypatch.setattr(report_mission, "read_trace", lambda *_: messages)
    output = tmp_path / "replay"
    monkeypatch.setattr("sys.argv", ["report_mission.py", str(tmp_path), "--output-dir", str(output)])
    report_mission.main()
    result = json.loads((output / "mowing-coverage.json").read_text())
    assert result["outcome"] == expected
    assert result["captured_from_start"] is capture_start
