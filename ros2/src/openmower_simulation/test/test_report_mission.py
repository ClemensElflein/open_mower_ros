"""Verify that mission reports use only recorded evidence for the selected outing."""

import hashlib
import json
import math

from nav_msgs.msg import Odometry
from openmower_interfaces.msg import HardwareStatus, MissionState
from openmower_map.storage import revision_of
import pytest
from std_msgs.msg import String

import report_mission
from report_mission import (
    HARDWARE, ODOM, PLAN, STATE, TRANSITIONS, MissionWindow, measured_poses, mission_window, write_mission_report,
)


def stamped(message, ms):
    """Set a ROS header from a fixture time in milliseconds."""
    message.header.stamp.sec, remainder = divmod(ms, 1000)
    message.header.stamp.nanosec = remainder * 1_000_000
    return message


def event(ms, revision, reason, *, session="mission", job="ci-job", outing=1, request=""):
    """Build a mission transition with a known session and revision."""
    return stamped(MissionState(
        session_id=session, revision=revision, reason_code=reason, job_id=job,
        outing_job_id=job, outing_sequence=outing, request_id=request,
    ), ms)


def pose(ms, x):
    """Place a timestamped odometry sample on the test path."""
    message = Odometry()
    message.pose.pose.position.x = x
    return stamped(message, ms)


def hardware(ms, rpm, session="hardware-a"):
    """Create a blade observation tied to a specific firmware session."""
    return stamped(HardwareStatus(session_id=session, online=True, blade_feedback_valid=True, blade_rpm=rpm), ms)


def test_authorized_outing_ends_at_its_first_verified_dock():
    """End the selected outing at its first confirmed charging event."""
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
    """Require transitions to establish exact boundaries despite repeated state updates."""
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
    """Reject stale, invalid or interrupted blade evidence between two poses."""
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
    """Do not infer completion from a clearance file alone."""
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
    """Reconstruct the outcome from recorded events independently of earlier reports."""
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


@pytest.mark.parametrize("missing", [
    None, "cut", "pause", "pose", "hardware", "credited_path", "map", "natural",
    "bounded_dock", "charge_before_dock", "other_outing", "no_post_charge_stop",
])
def test_bounded_replay_requires_its_cut_pause_and_physical_stop(tmp_path, monkeypatch, missing):
    """Require the recorded cut, pause and measured stop for a bounded run."""
    (tmp_path / "mower.yaml").write_text("nodes: {mission: {cut_width: 0.22, blade_confirmed_rpm: 1200}}")
    field = {"areas": [{"id": "lawn", "properties": {"type": "mow"},
                       "outline": [{"x": x, "y": y} for x, y in ((-1, -1), (2, -1), (2, 1), (-1, 1))]}],
             "docking_stations": []}
    field_data = json.dumps(field)
    dock_requested = missing in ("bounded_dock", "charge_before_dock", "other_outing", "no_post_charge_stop")
    (tmp_path / "data").mkdir()
    (tmp_path / "data" / "map.json").write_text(field_data + (" " if missing == "map" else ""))
    (tmp_path / "bounded-outing.json").write_text(json.dumps({
        "job_id": "ci-job", "area_id": "lawn", "plan_id": "plan",
        "map_sha256": hashlib.sha256(field_data.encode()).hexdigest(),
        "natural_completion": missing == "natural",
        "returned_to_recorded_dock": missing == "natural" or dock_requested,
        "minimum_verified_cut_segments": 1,
        "standstill_pose_stamp_ns": 1_500_000_000, "standstill_hardware_stamp_ns": 1_500_000_000,
    }))
    (tmp_path / "coverage-view.json").write_text("[-1, -1, 2, 1]")
    (tmp_path / "mowing-coverage.json").write_text(json.dumps({"outcome": report_mission.BOUNDED_OUTCOME}))
    cut = event(1350, 2, "SEGMENT_CUT")
    cut.plan_id, cut.area_id, cut.confirmed_index = "plan", "lawn", 7
    pause = event(1400, 3, "OPERATOR_PAUSE", request="ci-bounded-pause")
    pause.state = "Paused"
    blade = event(999, 4, "BLADE_CONFIRMED")
    blade.plan_id, blade.area_id = "plan", "lawn"
    transitions = [event(975, 1, "MOWING_AUTHORIZED", request="ci-start"), blade]
    if missing != "cut":
        transitions.append(cut)
    if missing == "natural":
        transitions.extend([
            event(1400, 3, "JOB_VERIFIED_COMPLETE"),
            event(1450, 5, "DOCK_CHARGING_CONFIRMED", job="", outing=0),
        ])
    elif missing != "pause":
        transitions.append(pause)
    if dock_requested:
        dock = event(1420, 5, "RETURN_TO_DOCK", request="ci-bounded-dock")
        dock.state = "DockTransit"
        approach = event(1430, 6, "DOCK_ALIGNED", outing=2 if missing == "other_outing" else 1)
        approach.state = "DockApproach"
        charge_time = {"charge_before_dock": 1410, "no_post_charge_stop": 1500}.get(missing, 1480)
        charge = event(charge_time, 7, "DOCK_CHARGING_CONFIRMED", outing=0)
        charge.state = "Docked"
        transitions.extend([dock, approach, charge])
    poses = [pose(1000 + 50 * i, min(i, 7) * 0.05) for i in range(10)]
    rpm = [hardware(1000 + 50 * i, 1700.0 if i <= 7 else 0.0) for i in range(10)]
    if missing != "pose":
        poses.append(pose(1500, 0.35))
    poses.append(pose(1550, 1.0))
    if missing != "hardware":
        stopped = hardware(1500, 0.0)
        stopped.dock_contact = stopped.charging = missing == "natural" or dock_requested
        rpm.append(stopped)
    y = 0.25 if missing == "credited_path" else 0
    plan = String(data=json.dumps({"job_id": "ci-job", "area_id": "lawn", "plan_id": "plan",
                                   "map_revision": revision_of(field),
                                   "segments": [{"kind": "cut", "points": [[i * 0.05, y] for i in range(8)]}]}))
    messages = {STATE: [], TRANSITIONS: transitions, ODOM: poses, HARDWARE: rpm, PLAN: [plan]}
    monkeypatch.setattr(report_mission, "read_trace", lambda *_: messages)
    output = tmp_path / "replay"
    monkeypatch.setattr("sys.argv", ["report_mission.py", str(tmp_path), "--output-dir", str(output)])
    report_mission.main()
    result = json.loads((output / "mowing-coverage.json").read_text())
    verified = missing in (None, "natural", "bounded_dock")
    assert result["bounded_cut_verified"] is verified
    if missing == "natural":
        assert result["outcome"] == "Mission completed"
        assert result["evidence_status"] == "complete"
        assert result["job_verified_complete_stamp_ns"] == 1_400_000_000
        assert result["dock_charging_confirmed_stamp_ns"] == 1_450_000_000
    else:
        assert result["outcome"] == (report_mission.BOUNDED_OUTCOME if verified else "Incomplete run")
        assert result["job_verified_complete_stamp_ns"] is None
        assert result["dock_charging_confirmed_stamp_ns"] == (1_480_000_000 if missing == "bounded_dock" else None)
    if missing in (None, "bounded_dock"):
        assert result["last_pose_stamp_ns"] == result["bounded_standstill_stamp_ns"] == 1_500_000_000
    if missing == "bounded_dock":
        assert result["evidence_status"] == "partial"
        assert result["evidence_notes"] == ["No verified mowing completion transition for the recorded job."]
