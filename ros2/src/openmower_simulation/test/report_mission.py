#!/usr/bin/env python3
"""Render the planned and measured paths from a retained mission artifact directory."""

import argparse
from bisect import bisect_left, bisect_right
from dataclasses import dataclass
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

from mission_path_report import MAX_POSE_GAP_NS, MAX_POSE_STEP_M, PoseSample, write_path_report
from openmower_interfaces.msg import HardwareStatus, MissionState


ODOM = "/simulation/observed_odom"
HARDWARE = "/hardware/status"
STATE = "/mission/state"
TRANSITIONS = "/mission/transitions"
PLAN = "/mission/active_plan"
TOPICS = {ODOM: Odometry, HARDWARE: HardwareStatus, STATE: MissionState, TRANSITIONS: MissionState, PLAN: String}
MAX_STATUS_AGE_NS = 500_000_000


def stamp_ns(message):
    stamp = message.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def read_mcap(path, messages, notes):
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
    try:
        data = load(path.read_text())
        if isinstance(data, dict):
            return data
    except (OSError, ValueError, yaml.YAMLError):
        pass
    notes.append(f"Missing or invalid {path.name}.")
    return {}


def positive(value):
    return value if type(value) in (float, int) and math.isfinite(value) and value > 0 else None


def configured_dimensions(config):
    logic = config.get("parameters", {}).get("mower_logic", {})
    overrides = config.get("nodes", {}).get("mission", {})
    return (positive(overrides.get("cut_width", logic.get("tool_width"))),
            positive(overrides.get("blade_confirmed_rpm", logic.get("mower_spinup_rpm"))))


def saved_target(work, notes):
    path = work / "coverage-target.json"
    if path.is_file():
        try:
            data = json.loads(path.read_text())
            bounds = data.get("bounds_m") if isinstance(data, dict) else data
            minimum = data.get("minimum_coverage_percent") if isinstance(data, dict) else None
            if minimum is not None and not (type(minimum) in (float, int) and 0 <= minimum <= 100):
                notes.append("Invalid minimum coverage in coverage-target.json.")
                minimum = None
            if (isinstance(bounds, list) and len(bounds) == 4
                    and all(type(value) in (float, int) and math.isfinite(value) for value in bounds)
                    and bounds[0] < bounds[2] and bounds[1] < bounds[3]):
                return box(*bounds), minimum
        except (OSError, ValueError):
            pass
        notes.append("Invalid coverage-target.json bounds.")
    return None, None


def job_of(state):
    return state.job_id or state.outing_job_id


@dataclass(frozen=True)
class MissionWindow:
    job_id: str | None = None
    start: int | None = None
    authorized_start: int | None = None
    completed: int | None = None
    docked: int | None = None
    end: int | None = None


def mission_window(snapshots, transitions, notes):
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
    return {"segments": [segment for plan in plans.values() for segment in plan["segments"]]}


def blade_status(message, threshold):
    rpm = abs(message.blade_rpm)
    if not (message.online and message.blade_feedback_valid and math.isfinite(rpm)):
        return None, False
    if rpm == 0:
        return False, True
    return (True if threshold is not None and rpm >= threshold else None), True


def measured_poses(messages, window, threshold):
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
    field = load_mapping(work / "data" / "map.json", json.loads, notes)
    if field and not field.get("areas"):
        notes.append("The saved map contains no field areas.")
    config = load_mapping(work / "mower.yaml", yaml.safe_load, notes)
    tool_width, threshold = configured_dimensions(config)
    if tool_width is None or threshold is None:
        notes.append("Configured tool width or blade RPM threshold is unavailable.")
    persisted_target, required_percent = saved_target(work, notes)
    if target is None:
        target = persisted_target
    elif persisted_target is None or not target.equals(persisted_target):
        required_percent = None
    messages = read_trace(work / "mission-trace", notes)
    window = mission_window(messages[STATE], messages[TRANSITIONS], notes)
    plan = accepted_plan(messages[PLAN], window.job_id, notes)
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
    if window.completed is None:
        notes.append("No verified mowing completion transition for the recorded job.")
    if (window.docked is None or not valid
            or not 0 <= window.docked - valid[-1].stamp_ns <= MAX_POSE_GAP_NS):
        notes.append("Ground truth through the verified return to charging is unavailable.")
    status = "missing" if not valid else "partial" if notes else "complete"
    if outcome is None:
        verified = captured_from_start and window.completed is not None and window.docked is not None
        outcome = "Mission completed" if verified else "Outcome unknown"
    output.mkdir(parents=True, exist_ok=True)
    metrics = write_path_report(
        output / "mowing-path.png", field=field, plan=plan, samples=samples, tool_width_m=tool_width,
        scenario=scenario, outcome=outcome, target=target, target_required_percent=required_percent,
        evidence_status={"missing": "Ground-truth evidence unavailable", "partial": "Partial recorded evidence",
                         "complete": "Captured from authorization through dock charging"}[status],
    )
    metrics.update(
        scenario=scenario, outcome=outcome, evidence_status=status, evidence_notes=notes,
        mission_job_id=window.job_id, captured_from_start=captured_from_start,
        authorized_start_stamp_ns=window.authorized_start, job_verified_complete_stamp_ns=window.completed,
        dock_charging_confirmed_stamp_ns=window.docked, first_pose_stamp_ns=valid[0].stamp_ns if valid else None,
        last_pose_stamp_ns=valid[-1].stamp_ns if valid else None, pose_count=len(valid),
        ground_truth_discontinuities=discontinuities, poses_without_fresh_blade_feedback=missing_feedback,
        tool_width_m=tool_width, blade_confirmation_rpm=threshold,
    )
    (output / "mowing-coverage.json").write_text(json.dumps(metrics, indent=2, allow_nan=False) + "\n")
    return metrics


def main():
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
