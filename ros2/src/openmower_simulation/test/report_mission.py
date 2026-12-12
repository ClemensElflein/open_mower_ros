#!/usr/bin/env python3
"""Render the planned and measured paths from a retained mission artifact directory."""

import argparse
from bisect import bisect_left, bisect_right
from dataclasses import dataclass, replace
import hashlib
from itertools import pairwise
import json
import math
from pathlib import Path

from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
from shapely.geometry import box
from std_msgs.msg import String
import yaml

from mission_path_report import (
    MAX_POSE_GAP_NS, MAX_POSE_STEP_M, PoseSample, buffered_swath, coverage_ratio, field_geometry, measured_paths,
    write_path_report,
)
from openmower_interfaces.msg import HardwareStatus, MissionState
from openmower_map.storage import revision_of


#: Measured chassis motion in the simulation world.
ODOM = "/simulation/observed_odom"
#: Source of blade speed, validity and hardware session data.
HARDWARE = "/hardware/status"
#: Periodic mission snapshots used to interpret observations.
STATE = "/mission/state"
#: Ordered mission events that define the authorized outing.
TRANSITIONS = "/mission/transitions"
#: Accepted path data published by the mission.
PLAN = "/mission/active_plan"
#: Message types needed to deserialize the report's MCAP records.
TOPICS = {ODOM: Odometry, HARDWARE: HardwareStatus, STATE: MissionState, TRANSITIONS: MissionState, PLAN: String}
#: Maximum blade feedback age in nanoseconds for a pose sample.
MAX_STATUS_AGE_NS = 500_000_000
#: Report label for a verified, limited number of cutting passes.
BOUNDED_OUTCOME = "Bounded cutting verified"
#: Minimum measured overlap with each planned pass.
MINIMUM_PASS_OVERLAP_PERCENT = 75.0
#: Required combined overlap across all credited swaths.
MINIMUM_CREDITED_OVERLAP_PERCENT = 90.0


def stamp_ns(message):
    """Read the observation time from a ROS header in nanoseconds."""
    stamp = message.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def read_mcap(path, messages, notes):
    """Decode selected records from one MCAP file and note unreadable messages."""
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(path), storage_id="mcap"), ConverterOptions("", ""))
    reader.set_filter(StorageFilter(topics=list(TOPICS)))
    decode_errors = set()
    while reader.has_next():
        topic, data, _, _ = reader.read_next_ext()
        if topic in TOPICS:
            try:
                messages[topic].append(deserialize_message(data, TOPICS[topic]))
            except Exception:
                decode_errors.add(topic)
    if decode_errors:
        notes.append(f"Could not decode some messages on {', '.join(sorted(decode_errors))}.")


def read_trace(bag, notes):
    """Collect the observation streams from all available parts of a mission bag."""
    messages = {topic: [] for topic in TOPICS}
    if (bag / "metadata.yaml").is_file():
        try:
            read_mcap(bag, messages, notes)
            return messages
        except (OSError, RuntimeError, ValueError):
            notes.append("The bag index could not be read. Recovered available MCAP files individually.")
            messages = {topic: [] for topic in TOPICS}
    elif bag.is_dir():
        notes.append("Bag metadata is missing.")
    files = sorted(bag.glob("*.mcap"), key=lambda path: int(path.name.split("_", 1)[0])
                   if path.name.split("_", 1)[0].isdigit() else 0)
    if not files:
        notes.append("No MCAP files were recorded.")
    for path in files:
        try:
            read_mcap(path, messages, notes)
        except (OSError, RuntimeError, ValueError):
            notes.append(f"Could not read all messages in {path.name}.")
    return messages


def load_mapping(path, load, notes):
    """Read a structured document and record missing or invalid input in the report."""
    try:
        data = load(path.read_text())
        if isinstance(data, dict):
            return data
    except (OSError, ValueError, yaml.YAMLError):
        pass
    notes.append(f"Missing or invalid {path.name}.")
    return {}


def positive(value):
    """Accept only finite, strictly positive numbers and exclude booleans."""
    return value if type(value) in (float, int) and math.isfinite(value) and value > 0 else None


def configured_dimensions(config):
    """Read cutting width and the speed threshold for confirmed cutting."""
    mission = config.get("nodes", {}).get("mission", {})
    return positive(mission.get("cut_width")), positive(mission.get("blade_confirmed_rpm"))


def valid_bounds(bounds):
    """Validate the coordinate limits for a rectangular report view."""
    return (isinstance(bounds, list) and len(bounds) == 4
            and all(type(value) in (float, int) and math.isfinite(value) for value in bounds)
            and bounds[0] < bounds[2] and bounds[1] < bounds[3])


def saved_view(work, notes):
    """Load optional plot bounds from the recorded run."""
    path = work / "coverage-view.json"
    if path.is_file():
        try:
            bounds = json.loads(path.read_text())
            if valid_bounds(bounds):
                return bounds
        except (OSError, ValueError):
            pass
        notes.append("Invalid coverage-view.json bounds.")
    return None


def saved_target(work, notes):
    """Load the independent target geometry and its coverage requirement."""
    path = work / "coverage-target.json"
    if path.is_file():
        try:
            data = json.loads(path.read_text())
            bounds = data.get("bounds_m") if isinstance(data, dict) else data
            minimum = data.get("minimum_coverage_percent") if isinstance(data, dict) else None
            if minimum is not None and not (type(minimum) in (float, int) and 0 <= minimum <= 100):
                notes.append("Invalid minimum coverage in coverage-target.json.")
                minimum = None
            if valid_bounds(bounds):
                return box(*bounds), minimum
        except (OSError, ValueError):
            pass
        notes.append("Invalid coverage-target.json bounds.")
    return None, None


def job_of(state):
    """Identify the job even when only the outing retains its ID."""
    return state.job_id or state.outing_job_id


@dataclass(frozen=True)
class MissionWindow:
    """Recorded job boundaries in nanoseconds. Missing evidence leaves the corresponding value unset."""

    job_id: str | None = None
    start: int | None = None
    authorized_start: int | None = None
    completed: int | None = None
    docked: int | None = None
    end: int | None = None


def mission_window(snapshots, transitions, notes):
    """Find the authorized job interval from transitions and supporting snapshots."""
    revisions = {}
    for message in sorted(snapshots, key=stamp_ns):
        revisions.setdefault((message.session_id, message.revision), message)
    # The transition preserves the completed job ID after the checkpoint clears it.
    recorded = {(message.session_id, message.revision): message for message in transitions}
    revisions.update(recorded)
    events = sorted((m for m in revisions.values() if stamp_ns(m) > 0), key=stamp_ns)
    authorized = [m for m in events if m.reason_code == "MOWING_AUTHORIZED" and m.job_id]
    starts = [m for m in authorized if m.request_id == "ci-start"]
    resumes = [m for m in authorized if m.request_id == "ci-resume"]
    jobs = {job_of(m) for m in (starts or resumes or events) if job_of(m)}
    if len(jobs) != 1:
        notes.append("The recording does not identify a single mowing job.")
        return MissionWindow()
    job_id = jobs.pop()
    original_start = next((m for m in starts if m.job_id == job_id), None)
    authorized_start = (stamp_ns(original_start) if original_start is not None
                        and (original_start.session_id, original_start.revision) in recorded else None)
    start = stamp_ns(original_start) if original_start is not None else next(
        stamp_ns(m) for m in events if job_of(m) == job_id
    )
    completed = docked = end = None
    completion_observed = 0
    return_outing = None
    for event in events:
        stamp = stamp_ns(event)
        if stamp < start:
            continue
        event_job = job_of(event)
        if event_job and event_job != job_id:
            end = stamp - 1
            break
        exact = (event.session_id, event.revision) in recorded
        if event.reason_code == "JOB_VERIFIED_COMPLETE" and event_job == job_id:
            completed = stamp if exact else None
            completion_observed = stamp
            return_outing = (event.session_id, event.outing_sequence)
        # Docked clears the outing fields. Its charging confirmation closes the
        # verified return only if the mission kept that outing up to this event.
        elif (return_outing is not None and stamp > completion_observed and event.session_id == return_outing[0]
              and event.reason_code == "DOCK_CHARGING_CONFIRMED"):
            if exact:
                docked = end = stamp
            else:
                # A repeated Docked snapshot may be newer than the actual
                # charge event. End at the last known returning observation.
                end = max((stamp_ns(m) for m in snapshots
                           if (m.session_id, m.outing_sequence) == return_outing and stamp_ns(m) < stamp),
                          default=completion_observed)
                notes.append("Dock charging is visible only in a retained state snapshot.")
            break
        elif return_outing != (event.session_id, event.outing_sequence):
            return_outing = None
    return MissionWindow(job_id, start, authorized_start, completed, docked, end)


def accepted_plan(records, job_id, notes):
    """Collect accepted segments for this job without duplicating repeated plans."""
    plans = {}
    for message in records:
        try:
            plan = json.loads(message.data)
            if job_id and plan.get("job_id") == job_id and plan.get("segments"):
                plans[plan["area_id"]] = plan
        except (AttributeError, KeyError, ValueError):
            notes.append("An active plan message could not be decoded.")
    if not plans:
        notes.append("No accepted coverage plan for the recorded job.")
    return {
        "segments": [segment for plan in plans.values() for segment in plan["segments"]],
        "accepted": list(plans.values()),
    }


def bounded_dock_stamp(events, authorized, paused, latest):
    """Correlate the explicit Dock command with this outing's charger transition."""
    outing = authorized.outing_sequence
    states = ("DockTransit", "DockApproach", "DockSettle", "DockReacquire")
    returning = False
    for event in events:
        stamp = stamp_ns(event)
        if stamp <= paused:
            continue
        if stamp >= latest:
            break
        same_outing = job_of(event) == authorized.job_id and event.outing_sequence == outing and outing != 0
        if returning:
            # Docked clears the outing but keeps the job in a mid-job return.
            if (event.state == "Docked" and event.reason_code == "DOCK_CHARGING_CONFIRMED"
                    and event.job_id == authorized.job_id):
                return stamp
            if not (same_outing and event.state in states):
                return None
        elif (same_outing and event.request_id == "ci-bounded-dock" and event.reason_code == "RETURN_TO_DOCK"
              and event.state in ("DockTransit", "DockSettle")):
            returning = True
    return None


def bounded_end(scope, window, plan, messages, field):
    """Find the deliberately stopped endpoint only when the bag corroborates it."""
    plan_id = scope.get("plan_id")
    area_id = scope.get("area_id")
    accepted = next((entry for entry in plan["accepted"]
                     if entry.get("plan_id") == plan_id and entry.get("area_id") == area_id), None)
    if not window.authorized_start or scope.get("job_id") != window.job_id or accepted is None:
        return None
    if accepted.get("map_revision") != revision_of(field):
        return None
    expected = scope.get("minimum_verified_cut_segments")
    pose_stamp = scope.get("standstill_pose_stamp_ns")
    blade_stamp = scope.get("standstill_hardware_stamp_ns")
    if (type(expected) is not int or expected <= 0 or type(pose_stamp) is not int or type(blade_stamp) is not int
            or abs(pose_stamp - blade_stamp) > MAX_POSE_GAP_NS):
        return None
    if window.end is not None and window.docked is None and max(pose_stamp, blade_stamp) > window.end:
        return None
    events = messages[TRANSITIONS]
    authorized = next((event for event in events if stamp_ns(event) == window.authorized_start
                       and event.job_id == window.job_id and event.request_id == "ci-start"), None)
    if authorized is None:
        return None
    events = sorted((event for event in events if event.session_id == authorized.session_id), key=stamp_ns)
    latest = min(pose_stamp, blade_stamp)
    if scope.get("natural_completion"):
        if not (scope.get("returned_to_recorded_dock") and window.completed and window.docked):
            return None
        stop_cutting = window.completed
    else:
        pauses = [
            stamp_ns(event) for event in events
            if job_of(event) == window.job_id and event.state == "Paused"
            and event.reason_code == "OPERATOR_PAUSE" and event.request_id == "ci-bounded-pause"
            and window.authorized_start < stamp_ns(event) <= latest
        ]
        if not pauses:
            return None
        stop_cutting = min(pauses)
    planned = {index: segment["points"] for index, segment in enumerate(accepted["segments"])
               if segment["kind"] == "cut" and len(segment["points"]) >= 2}
    prefix = list(planned)[:expected]
    starts, verified = {}, {}
    for event in events:
        stamp = stamp_ns(event)
        index = event.segment_index
        if not (event.job_id == window.job_id and event.plan_id == plan_id and event.area_id == area_id
                and index in prefix and window.authorized_start < stamp < stop_cutting):
            continue
        if event.reason_code == "BLADE_CONFIRMED":
            starts[index] = stamp
        if (event.reason_code == "SEGMENT_CUT" and index in starts
                and event.confirmed_index == len(planned[index]) - 1):
            verified[index] = (index, starts.pop(index), stamp, planned[index])
    if len(verified) < expected:
        return None
    pose = next((message for message in messages[ODOM] if stamp_ns(message) == pose_stamp), None)
    hardware = next((message for message in messages[HARDWARE] if stamp_ns(message) == blade_stamp), None)
    if not (pose and hardware and hardware.online and hardware.blade_feedback_valid and abs(hardware.blade_rpm) < 1
            and math.hypot(pose.twist.twist.linear.x, pose.twist.twist.linear.y) < 0.01
            and abs(pose.twist.twist.angular.z) < 0.03):
        return None
    docked = None
    if scope.get("returned_to_recorded_dock"):
        docked = (window.docked if scope.get("natural_completion")
                  else bounded_dock_stamp(events, authorized, stop_cutting, latest))
        if not (docked and 0 < latest - docked <= MAX_POSE_GAP_NS and hardware.dock_contact and hardware.charging):
            return None
    elif latest - stop_cutting > 15_000_000_000:
        return None
    return max(pose_stamp, blade_stamp), docked, [verified[index] for index in prefix]


def bounded_coverage(credits, samples, field, tool_width):
    """Score measured swaths against each credited pass and their combined area."""
    lawn = field_geometry(field).lawn
    per_pass, all_planned, all_measured = [], [], []
    for index, start, end, planned in credits:
        paths, _ = measured_paths(sample for sample in samples if start <= sample.stamp_ns <= end)
        planned_swath = buffered_swath([planned], lawn, tool_width)
        measured_swath = buffered_swath(paths[True], lawn, tool_width)
        area, overlap = coverage_ratio(measured_swath, planned_swath)
        per_pass.append({"segment_index": index, "observed_credited_area_m2": area, "credited_overlap_percent": overlap})
        all_planned.append(planned)
        all_measured.extend(paths[True])
    planned = buffered_swath(all_planned, lawn, tool_width)
    measured = buffered_swath(all_measured, lawn, tool_width)
    area, overlap = coverage_ratio(measured, planned)
    return {
        "bounded_credited_passes": per_pass,
        "bounded_planned_swath_m2": planned.area if planned is not None else None,
        "bounded_observed_credited_swath_m2": area,
        "bounded_credited_overlap_percent": overlap,
    }


def blade_status(message, threshold):
    """Return the cutting state and whether the speed observation is usable."""
    rpm = abs(message.blade_rpm)
    if not (message.online and message.blade_feedback_valid and math.isfinite(rpm)):
        return None, False
    if rpm == 0:
        return False, True
    return (True if threshold is not None and rpm >= threshold else None), True


def measured_poses(messages, window, threshold):
    """Match chassis samples to fresh hardware evidence within the outing."""
    mission = sorted(messages[STATE] + messages[TRANSITIONS], key=stamp_ns)
    mission_times = [stamp_ns(message) for message in mission]
    hardware = sorted((m for m in messages[HARDWARE] if stamp_ns(m) > 0), key=stamp_ns)
    hardware_times = [stamp_ns(message) for message in hardware]
    hardware_blade = [blade_status(message, threshold) for message in hardware]
    samples = []
    missing_feedback = 0
    previous_following = 0
    for pose in messages[ODOM]:
        stamp = stamp_ns(pose)
        if stamp <= 0 or (window.start is not None and stamp < window.start):
            continue
        if window.end is not None and stamp > window.end:
            continue
        position = pose.pose.pose.position
        mission_idx = bisect_right(mission_times, stamp) - 1
        mission_session = None
        if mission_idx >= 0 and stamp - mission_times[mission_idx] <= MAX_STATUS_AGE_NS:
            mission_session = mission[mission_idx].session_id
        previous = bisect_right(hardware_times, stamp) - 1
        following = bisect_left(hardware_times, stamp)
        hardware_session = hardware[previous].session_id if previous >= 0 else None
        session = (mission_session, hardware_session)
        cutting = None
        fresh = (previous >= 0 and following < len(hardware)
                 and hardware_session and hardware_session == hardware[following].session_id
                 and stamp - hardware_times[previous] <= MAX_STATUS_AGE_NS
                 and hardware_times[following] - stamp <= MAX_STATUS_AGE_NS)
        if fresh and hardware_blade[previous][1] and hardware_blade[following][1]:
            if window.job_id and hardware_blade[previous][0] == hardware_blade[following][0]:
                cutting = hardware_blade[previous][0]
            if (cutting is not None and samples and samples[-1].session == session
                    and samples[-1].blade_cutting == cutting
                    and 0 < stamp - samples[-1].stamp_ns <= MAX_POSE_GAP_NS):
                # A pose interval can span an RPM report that neither pose brackets.
                for index in range(previous_following, previous):
                    observed, usable = hardware_blade[index]
                    if not usable or hardware[index].session_id != hardware_session:
                        missing_feedback += 1
                        cutting = None
                        break
                    if observed != cutting:
                        cutting = None
                        break
        else:
            missing_feedback += 1
        samples.append(PoseSample(stamp, position.x, position.y, cutting, session))
        previous_following = following
    return samples, missing_feedback


def write_mission_report(work, *, scenario, outcome, target=None, output_dir=None):
    """Write the mission PNG and measurements without requiring a running ROS graph."""
    work = Path(work)
    output = Path(output_dir) if output_dir is not None else work
    notes = []
    map_path = work / "data" / "map.json"
    field = load_mapping(map_path, json.loads, notes)
    if field and not field.get("areas"):
        notes.append("The saved map contains no field areas.")
    config = load_mapping(work / "mower.yaml", yaml.safe_load, notes)
    tool_width, threshold = configured_dimensions(config)
    if tool_width is None or threshold is None:
        notes.append("Configured tool width or blade RPM threshold is unavailable.")
    persisted_target, required_percent = saved_target(work, notes)
    view_bounds = saved_view(work, notes)
    if target is None:
        target = persisted_target
    elif persisted_target is None or not target.equals(persisted_target):
        required_percent = None
    messages = read_trace(work / "mission-trace", notes)
    window = mission_window(messages[STATE], messages[TRANSITIONS], notes)
    plan = accepted_plan(messages[PLAN], window.job_id, notes)
    scope_path = work / "bounded-outing.json"
    scope = load_mapping(scope_path, json.loads, notes) if scope_path.is_file() else {}
    map_sha = None
    if scope and map_path.is_file():
        map_sha = hashlib.sha256(map_path.read_bytes()).hexdigest()
    bound_sha = scope.get("map_sha256")
    if scope and (not bound_sha or bound_sha != map_sha):
        notes.append("The saved map does not match the bounded outing's source fingerprint.")
        bounded = None
    else:
        bounded = bounded_end(scope, window, plan, messages, field) if scope else None
    bounded_stop, bounded_docked, credits = bounded if bounded else (None, None, [])
    if bounded_stop is not None:
        window = replace(window, end=bounded_stop, docked=bounded_docked or window.docked)
    samples, missing_feedback = measured_poses(messages, window, threshold)
    valid = [sample for sample in samples if all(map(math.isfinite, sample.point))]
    captured_from_start = bool(
        valid and window.authorized_start is not None
        and 0 <= valid[0].stamp_ns - window.authorized_start <= MAX_POSE_GAP_NS
    )
    if not captured_from_start:
        notes.append("Ground truth from the original CI authorization is unavailable.")
    if not valid:
        notes.append("No usable simulator ground-truth poses.")
    discontinuities = len(samples) - len(valid) + sum(
        not 0 < second.stamp_ns - first.stamp_ns <= MAX_POSE_GAP_NS
        or math.dist(first.point, second.point) >= MAX_POSE_STEP_M
        for first, second in pairwise(valid)
    )
    if discontinuities:
        notes.append("The recorded ground-truth trace contains discontinuities.")
    if missing_feedback:
        notes.append("Some ground-truth poses lack corroborating fresh blade feedback.")
    bounded_verified = False
    bounded_metrics = {}
    if bounded_stop is not None and captured_from_start and not discontinuities and not missing_feedback:
        observed, _ = measured_paths(samples)
        measured_distance = sum(math.dist(a, b) for line in observed[True] for a, b in pairwise(line))
        bounded_metrics = bounded_coverage(credits, samples, field, tool_width)
        minimum_area = scope.get("minimum_observed_cut_area_m2", 0.0)
        bounded_verified = (
            type(minimum_area) in (int, float) and math.isfinite(minimum_area) and minimum_area >= 0
            and measured_distance > 0.25
            and (bounded_metrics["bounded_observed_credited_swath_m2"] or 0) >= minimum_area
            and (bounded_metrics["bounded_credited_overlap_percent"] or 0) >= MINIMUM_CREDITED_OVERLAP_PERCENT
            and all((cut["credited_overlap_percent"] or 0) >= MINIMUM_PASS_OVERLAP_PERCENT
                    for cut in bounded_metrics["bounded_credited_passes"])
        )
    if scope_path.is_file() and not bounded_verified:
        notes.append("Recorded cutting and physical standstill do not substantiate the bounded outing.")
    if window.completed is None:
        notes.append("No verified mowing completion transition for the recorded job.")
    observed_docking = window.docked is not None and valid and (
        0 <= window.docked - valid[-1].stamp_ns <= MAX_POSE_GAP_NS
        or (bounded_docked and any(abs(window.docked - sample.stamp_ns) <= MAX_POSE_GAP_NS for sample in valid))
    )
    if not observed_docking:
        notes.append("Ground truth through the verified return to charging is unavailable.")
    status = "missing" if not valid else "partial" if notes else "complete"
    if outcome == BOUNDED_OUTCOME or (outcome is None and scope_path.is_file()):
        if bounded_verified and scope.get("natural_completion"):
            outcome = "Mission completed"
        else:
            outcome = BOUNDED_OUTCOME if bounded_verified else "Incomplete run"
    elif outcome is None:
        verified = captured_from_start and window.completed is not None and window.docked is not None
        outcome = "Mission completed" if verified else "Outcome unknown"
    output.mkdir(parents=True, exist_ok=True)
    metrics = write_path_report(
        output / "mowing-path.png", field=field, plan=plan, samples=samples, tool_width_m=tool_width,
        scenario=scenario, outcome=outcome, target=target, target_required_percent=required_percent, view_bounds=view_bounds,
        credited=bounded_metrics if outcome == BOUNDED_OUTCOME else None,
        evidence_status="Recorded through bounded standstill" if bounded_verified and not scope.get("natural_completion")
        else {
            "missing": "Ground-truth evidence unavailable", "partial": "Partial recorded evidence",
            "complete": "Captured from authorization through dock charging",
        }[status],
    )
    metrics.update(
        scenario=scenario, outcome=outcome, evidence_status=status, evidence_notes=notes,
        mission_job_id=window.job_id, captured_from_start=captured_from_start,
        bounded_cut_verified=bounded_verified,
        bounded_standstill_stamp_ns=bounded_stop if bounded_verified else None,
        authorized_start_stamp_ns=window.authorized_start, job_verified_complete_stamp_ns=window.completed,
        dock_charging_confirmed_stamp_ns=window.docked, first_pose_stamp_ns=valid[0].stamp_ns if valid else None,
        last_pose_stamp_ns=valid[-1].stamp_ns if valid else None, pose_count=len(valid),
        ground_truth_discontinuities=discontinuities, poses_without_fresh_blade_feedback=missing_feedback,
        tool_width_m=tool_width, blade_confirmation_rpm=threshold,
    )
    metrics.update(bounded_metrics)
    if map_sha is not None:
        metrics["map_sha256"] = map_sha
    (output / "mowing-coverage.json").write_text(json.dumps(metrics, indent=2, allow_nan=False) + "\n")
    return metrics


def main():
    """Rebuild a mission report from the saved trace and configuration."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("work", metavar="MISSION_DIR", type=Path)
    parser.add_argument("--output-dir", type=Path, help="Write the report outside the retained mission directory")
    parser.add_argument("--scenario", help="Scenario label shown in the report")
    parser.add_argument("--outcome", help="Test outcome shown in the report")
    args = parser.parse_args()
    prior = args.work / "mowing-coverage.json"
    previous = load_mapping(prior, json.loads, []) if prior.is_file() else {}
    # Later runtime checks can fail after the job is docked. Preserve that known
    # outcome, and reassess completion from the MCAP files available on replay.
    incomplete = "Incomplete run" if previous.get("outcome") == "Incomplete run" else None
    write_mission_report(
        args.work, scenario=args.scenario or previous.get("scenario") or args.work.name,
        outcome=args.outcome or incomplete, output_dir=args.output_dir,
    )


if __name__ == "__main__":
    main()
