#!/usr/bin/env python3
"""Verify physical mowing on retained operator maps with the fast or Gazebo V2 plant."""

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import uuid

import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PolygonStamped
from nav2_msgs.action import NavigateToPose
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from shapely import affinity
from shapely.geometry import Point, Polygon
from shapely.ops import unary_union
import yaml

from mission_path_report import field_geometry
from mission_roundtrip import Scenario, prepare, saved_progress, stamp_ns
from openmower_bringup.configuration import validated_initial_pose
from openmower_bringup.runtime import runtime
from openmower_map.geometry import active_shapes
from openmower_map.storage import parse_json, revision_of, ring_points, selected_dock, validate_document
from report_mission import BOUNDED_OUTCOME, write_mission_report
from ros_process import check_launch_log
from swept_footprint import verify_physical_travel, verify_stationary_start


def dock_geometry(field, footprint, approach_distance):
    dock = selected_dock(field)
    if dock is None:
        raise ValueError("A real-map fixture needs a recorded docking station")
    x, y = dock["position"]["x"], dock["position"]["y"]
    heading = dock["heading"]
    position = (x, y, heading)
    approach = dock.get("approach_position", {
        "x": x - approach_distance * math.cos(heading), "y": y - approach_distance * math.sin(heading),
    })
    body = affinity.translate(affinity.rotate(Polygon(footprint), heading, origin=(0, 0), use_radians=True), x, y)
    sweep = body.union(affinity.translate(body, approach["x"] - x, approach["y"] - y)).convex_hull
    return position, Point(approach["x"], approach["y"]), body, sweep


def select_area(field, profile, initial_pose=None):
    notes = []
    driving, obstacles = active_shapes(field, notes)
    exclusions = unary_union(obstacles)
    drivable = unary_union(driving).difference(exclusions)
    cutting_exclusions = field_geometry(field).cut_exclusions
    footprint = json.loads(profile["navigation"]["footprint"])
    coverage = profile["coverage"]
    clearance = coverage["minimum_clearance_radius"] + coverage["minimum_tracking_margin"]
    dock, approach, dock_body, dock_sweep = dock_geometry(
        field, footprint, profile["mission"].get("dock_approach_distance", 1.0))
    inner = drivable.buffer(-clearance)
    connected = next((piece for piece in getattr(inner, "geoms", (inner,)) if piece.covers(approach)), Polygon())
    berth_clear = drivable.covers(dock_sweep)
    choices, previews = [], []
    for area in field["areas"]:
        properties = area.get("properties", {})
        if properties.get("type") != "mow" or not properties.get("active", True) or not properties.get("mowable", True):
            continue
        lawn = Polygon(ring_points(area["outline"]))
        if not lawn.is_valid:
            continue
        lawn = lawn.intersection(drivable).difference(cutting_exclusions)
        inset = lawn.buffer(-clearance)
        parts = [piece for piece in getattr(inset, "geoms", (inset,)) if piece.area >= 0.25]
        reachable = any(piece.intersection(connected).area > 0.05 for piece in parts)
        previews.append({"area_id": area["id"], "name": properties.get("name"),
                         "connected_to_approach": reachable, "clear_interior_m2": inset.area,
                         "usable_clear_components": len(parts)})
        if parts and (initial_pose is None or any(part.covers(Point(*initial_pose[:2])) for part in parts)):
            choices.append((reachable, inset.geom_type != "Polygon", lawn.area, area, lawn))
    if not choices:
        if initial_pose is not None:
            raise ValueError("The fixture start is outside the clear interior of an active mowing area")
        raise ValueError("The map has no active lawn with a connected clear interior for the stock mower")
    reachable, _, _, area, lawn = min(choices, key=lambda value: (not value[0], *value[1:3], value[3]["id"]))
    preview = {
        "kind": "conservative geometric preview",
        "recorded_dock_pose": dock,
        "dock_body_overhang_m2": dock_body.difference(drivable).area,
        "dock_approach_sweep_clear": berth_clear,
        "planning_clearance_radius_m": clearance,
        "selected_dock_route_qualified": berth_clear and reachable,
        "selected_area_connected_to_approach": reachable,
        "areas": previews,
        "map_diagnostics": notes,
    }
    return area, lawn, drivable, exclusions, preview


def dock_blocker(preview):
    if preview["selected_dock_route_qualified"]:
        return None
    reasons = ["Mowing blocked at the recorded dock."]
    if preview["dock_body_overhang_m2"] > 0:
        reasons.append(f"{preview['dock_body_overhang_m2']:.3f} m² of the docked chassis lies outside the drivable map.")
    elif not preview["dock_approach_sweep_clear"]:
        reasons.append("The chassis would leave the drivable map along the dock approach.")
    if not preview["selected_area_connected_to_approach"]:
        reasons.append(f"No path reaches the lawn at {preview['planning_clearance_radius_m']:.3f} m clearance.")
    return " ".join([*reasons, "Check the saved dock and access areas."])


def save_view(work, lawn, travel=()):
    focus = lawn.union(unary_union([Point(x, y) for x, y, _, _ in travel]))
    x0, y0, x1, y1 = focus.bounds
    bounds = [x0 - 0.6, y0 - 0.6, x1 + 0.6, y1 + 0.6]
    (work / "coverage-view.json").write_text(json.dumps(bounds) + "\n")


def wait_for_footprint(scenario, pose, chassis_footprint, location):
    center_x = sum(x for x, _ in chassis_footprint) / len(chassis_footprint)
    center_y = sum(y for _, y in chassis_footprint) / len(chassis_footprint)
    c, s = math.cos(pose[2]), math.sin(pose[2])
    expected = pose[0] + c * center_x - s * center_y, pose[1] + s * center_x + c * center_y

    def published_center():
        message = scenario.global_footprint
        if not message or message.header.frame_id != "map" or not message.polygon.points:
            return None
        points = message.polygon.points
        return sum(point.x for point in points) / len(points), sum(point.y for point in points) / len(points)

    def at_expected_pose():
        center = published_center()
        return center is not None and math.dist(center, expected) < 0.08

    try:
        scenario.wait(at_expected_pose, f"Nav2 map-frame footprint at the {location}", 20)
    except RuntimeError as error:
        raise RuntimeError(f"{error} Footprint centre {published_center()}, expected {expected}") from error


def matches_pose(scenario, target, *, position_tolerance=0.04, heading_tolerance=0.08):
    if not scenario.physical_trace:
        return False
    x, y, heading, _ = scenario.physical_trace[-1]
    return (math.dist((x, y), target[:2]) < position_tolerance
            and abs(math.remainder(heading - target[2], math.tau)) < heading_tolerance)


def write_metrics(work, metrics):
    (work / "measured-clearance.json").write_text(json.dumps(metrics, indent=2, allow_nan=False) + "\n")


def check_navigator_response(scenario, client):
    # Lifecycle readiness alone does not establish that the action server can reply.
    # Query an unused goal ID so this check cannot start or cancel any motion.
    try:
        scenario.wait(client.service_is_ready, "Nav2 NavigateToPose result service discovery")
        request = NavigateToPose.Impl.GetResultService.Request()
        request.goal_id.uuid = list(uuid.uuid4().bytes)
        reply = client.call_async(request)
        scenario.wait(reply.done, "a reply from Nav2 before mowing authorization")
        if reply.result().status != GoalStatus.STATUS_UNKNOWN:
            raise RuntimeError("Nav2 recognized an unused goal ID. Check for another running simulator.")
    finally:
        scenario.node.destroy_client(client)


def follow_mower(work):
    log_path = work / "gazebo-camera.log"
    request = ('track_mode: FOLLOW follow_target {name: "mower"} '
               'follow_offset {x: -1.25 y: -0.8 z: 1.25} follow_pgain: 0.08 track_pgain: 0.08')
    try:
        with log_path.open("w") as log:
            subprocess.run(["gz", "topic", "-t", "/gui/track", "-m", "gz.msgs.CameraTrack", "-p", request],
                           stdout=log, stderr=subprocess.STDOUT, check=True, timeout=5)
    except (OSError, subprocess.SubprocessError) as error:
        print(f"Could not follow the mower in Gazebo. {error}. See {log_path}.", file=sys.stderr)


def watch_docked_mower(scenario, dock):
    def viewer_closed():
        if scenario.physical_trace:
            verify_stationary_start(scenario.physical_trace, dock)
            scenario.physical_trace.clear()
        assert scenario.motion_permits == 0, "Motion was authorized while the dock route was blocked"
        return scenario.viewer.poll() is not None

    try:
        scenario.wait(viewer_closed, "Gazebo window to close", math.inf)
    except (KeyboardInterrupt, ExternalShutdownException):
        # The clearance check has finished. Ctrl+C is a normal way to close this view.
        pass


def drive(scenario, map_path, selection, profile, source_sha, minimum_area, pass_goal, *, gui, initial_pose):
    area, lawn, drivable, exclusions, dock_preview = selection
    dock = dock_preview["recorded_dock_pose"]
    from_dock = initial_pose is None
    start = dock if from_dock else initial_pose
    location = "recorded dock" if from_dock else "configured lawn pose"
    blocked = dock_blocker(dock_preview) if from_dock else None
    simulation = dict(zip(("dock_x", "dock_y", "dock_yaw"), dock))
    if not from_dock:
        simulation["initial_pose"] = initial_pose
    print(f"Starting at the {location}.", flush=True)
    source, data = prepare(scenario.work, "v2", source_map=map_path, simulation=simulation,
                           plant_backend=scenario.backend)
    assert hashlib.sha256((data / "map.json").read_bytes()).hexdigest() == source_sha, (
        "Map source changed before the driving test")
    scenario.global_footprint = None
    footprint_sub = scenario.node.create_subscription(
        PolygonStamped, "global_costmap/published_footprint",
        lambda value: scenario.observe("global_footprint", value), qos_profile_sensor_data,
    )
    if not blocked and scenario.backend == "gazebo":
        navigator = scenario.node.create_client(NavigateToPose.Impl.GetResultService, "navigate_to_pose/_action/get_result")
    recorder, _ = scenario.launch_graph(source, data, simulation_yard="starter")
    tool_width = yaml.safe_load(source.read_text())["parameters"]["mower_logic"]["tool_width"]
    scenario.wait(lambda: scenario.hardware and scenario.hardware.online and scenario.pose
                  and scenario.hardware.dock_contact == from_dock and scenario.hardware.charging == from_dock
                  and matches_pose(scenario, start), f"chassis pose and charging status at the {location}", 30)
    if gui:
        # Connect only after physics is live. Stop the viewer's process group
        # before the server disappears, even when launch runs without a terminal.
        scenario.viewer = scenario.launch("gazebo-gui", ["gz", "sim", "-g", "-v", "1"])
    assert hashlib.sha256((data / "map.json").read_bytes()).hexdigest() == source_sha, (
        "Bringup changed the saved map")
    scenario.wait_for_navigation()
    scenario.check_navigation_clock()
    expected_state = "Docked" if from_dock else "Ready"
    scenario.wait(lambda: scenario.state and scenario.state.state in (expected_state, "Emergency"),
                  f"mission status at the {location}")
    if scenario.state.state == "Emergency":
        assert scenario.state.reason_code == "HARDWARE_STATUS_UNKNOWN", scenario.state.reason_code
        scenario.wait(lambda: scenario.hardware.emergency_known and not scenario.hardware.emergency_active
                      and "AcknowledgeEmergency" in scenario.state.allowed_commands and scenario.actuators_stopped(),
                      "fresh cleared startup hardware status with no motion")
        scenario.send("AcknowledgeEmergency", "startup-ack")
        scenario.wait(lambda: scenario.state.state == expected_state and not scenario.hardware.emergency_latched,
                      f"{location} after startup hardware acknowledgement")
    footprint = json.loads(profile["navigation"]["footprint"])
    wait_for_footprint(scenario, start, footprint, location)
    scenario.node.destroy_subscription(footprint_sub)
    if not blocked:
        if gui:
            follow_mower(scenario.work)
        if scenario.backend == "gazebo":
            check_navigator_response(scenario, navigator)
        scenario.wait(lambda: scenario.localization and scenario.localization.position_valid
                      and scenario.localization.heading_valid, f"valid localization at the {location}")
    scenario.wait(scenario.actuators_stopped, "stationary ground truth before mowing authorization")
    verify_stationary_start(scenario.physical_trace, start)
    assert scenario.motion_permits == 0, "Motion was authorized during startup"
    metrics = {
        "source_map": map_path.parent.name,
        "map_sha256": source_sha,
        "selected_area_id": area["id"],
        "selected_area_name": area["properties"].get("name"),
        "recorded_dock_pose_verified": from_dock,
        "dock_route": dock_preview,
        "start": location,
        "initial_pose": start,
        "test_scope": "bounded cutting passes and return to recorded dock" if from_dock else "bounded in-field cutting passes",
        "verified_cut_segments": [],
        "selected_mowable_area_m2": lawn.area,
    }
    if blocked:
        metrics.update(test_scope="dock clearance and standstill", drive_blocked=blocked,
                       physical_standstill_verified=True)
        write_metrics(scenario.work, metrics)
        if gui:
            scenario.stop(recorder)
            # Show the current clearance result while the window is open.
            publish_attempt(scenario.work.parent, scenario.work)
            print(f"{blocked} The mower stays docked. Close Gazebo or press Ctrl+C to exit.", flush=True)
            watch_docked_mower(scenario, dock)
        raise RuntimeError(blocked)
    write_metrics(scenario.work, metrics)
    scenario.physical_trace[:] = scenario.physical_trace[-1:]
    scenario.send("StartMowing", "start", area["id"])
    scenario.wait(lambda: scenario.state.job_id and scenario.state.area_id == area["id"],
                  "authorized mowing job on the selected area")
    job = scenario.state.job_id
    scenario.wait(lambda: scenario.active_plan and scenario.active_plan["job_id"] == job
                  and scenario.active_plan["area_id"] == area["id"], "accepted coverage plan on original area", 20)
    plan = scenario.active_plan
    planned = {index for index, segment in enumerate(plan["segments"]) if segment["kind"] == "cut"}
    assert planned, "Accepted plan contains no cutting paths"
    expected_passes = pass_goal if pass_goal is not None else min(3, len(planned))
    assert len(planned) >= expected_passes, f"Expected {expected_passes} planned cutting passes, got {len(planned)}"
    if gui:
        area_name = metrics["selected_area_name"] or area["id"]
        print(f"Mowing {area_name}. Gazebo will close after {expected_passes} verified passes and a stop.", flush=True)
    metrics.update(planned_cut_segments=sorted(planned), minimum_verified_cut_segments=expected_passes)
    write_metrics(scenario.work, metrics)

    def verified_segments():
        passes = {
            event.segment_index: event.confirmed_index for event in scenario.transitions
            if event.reason_code == "SEGMENT_CUT" and event.job_id == job and event.plan_id == plan["plan_id"]
            and event.segment_index in planned and event.confirmed_index > 0
        }
        if sorted(passes) != metrics["verified_cut_segments"]:
            metrics.update(verified_cut_segments=sorted(passes), verified_samples_by_segment=passes)
            write_metrics(scenario.work, metrics)
            if gui:
                print(f"Verified {len(passes)} of {expected_passes} cutting passes.", flush=True)
        if scenario.state.state in ("Paused", "Emergency"):
            raise RuntimeError(f"Mowing stopped before verification. {scenario.state.reason_code} {scenario.state.detail}")
        return passes

    extra_passes = max(0, expected_passes - 3)
    scenario.wait(lambda: len(verified_segments()) >= expected_passes,
                  f"{expected_passes} verified cutting passes on the saved lawn", 155 + 40 * extra_passes)
    verified = verified_segments()
    finished = None
    if set(verified) == planned:
        def all_passes_committed():
            return next((event for event in scenario.transitions if event.job_id == job
                         and event.reason_code in ("JOB_VERIFIED_COMPLETE", "NEXT_AREA")), None)

        scenario.wait(all_passes_committed, "durable completion of the selected saved area", 10)
        finished = all_passes_committed()
    natural_return = from_dock and finished is not None and finished.reason_code == "JOB_VERIFIED_COMPLETE"
    if not natural_return:
        scenario.send("Pause", "bounded-pause")
        count = scenario.observed_counts["hardware"]
        scenario.wait(lambda: scenario.state.state == "Paused"
                      and scenario.state.substate not in ("Cancelling", "PreviousActionPending", "WaitingForActionResult")
                      and scenario.observed_counts["hardware"] >= count + 2 and scenario.actuators_stopped(),
                      "paused with the previous action idle and independently measured standstill", 15)
    metrics.update(verified_cut_segments=sorted(verified), verified_samples_by_segment=verified,
                   selected_area_passes_complete=set(verified) == planned)
    saved_job, _, saved_segment, saved_index = saved_progress(data)
    if set(verified) != planned:
        assert (saved_job == job and (saved_segment, saved_index) >= (max(verified), verified[max(verified)]))
    metrics.update(checkpoint_cut_segment=saved_segment, checkpoint_confirmed_index=saved_index)

    if from_dock:
        if not natural_return:
            scenario.send("Dock", "bounded-dock")
        scenario.wait(lambda: scenario.state.state == "Docked" and scenario.state.reason_code == "DOCK_CHARGING_CONFIRMED"
                      and scenario.hardware.dock_contact and scenario.hardware.charging
                      and matches_pose(scenario, dock, position_tolerance=0.10, heading_tolerance=0.23)
                      and scenario.actuators_stopped(),
                      "bounded outing returned to the original dock and charged", 75)
        scenario.wait(lambda: any(event.reason_code == "DOCK_CHARGING_CONFIRMED" for event in scenario.transitions),
                      "recorded dock charging transition")
        charge = max(stamp_ns(event) for event in scenario.transitions
                     if event.reason_code == "DOCK_CHARGING_CONFIRMED")
        scenario.wait(lambda: scenario.truth_stamp_ns > charge and stamp_ns(scenario.hardware) > charge
                      and scenario.hardware.dock_contact and scenario.hardware.charging and scenario.actuators_stopped(),
                      "fresh physical standstill after charging confirmation")
    stop = {
        "job_id": job, "area_id": area["id"], "plan_id": plan["plan_id"],
        "map_sha256": source_sha,
        "minimum_verified_cut_segments": expected_passes, "returned_to_recorded_dock": from_dock,
        "natural_completion": natural_return,
        "minimum_observed_cut_area_m2": minimum_area,
        "standstill_pose_stamp_ns": scenario.truth_stamp_ns, "standstill_hardware_stamp_ns": stamp_ns(scenario.hardware),
    }
    metrics["returned_to_recorded_dock"] = from_dock
    metrics["full_job_finished_and_charged"] = natural_return
    metrics["physical_standstill_verified"] = True
    blade_radius = tool_width / 2
    metrics.update(verify_physical_travel(scenario.physical_trace, drivable, lawn, exclusions, footprint, blade_radius))
    count = scenario.observed_counts["hardware"]
    scenario.wait(lambda: scenario.observed_counts["hardware"] >= count + 3 and scenario.actuators_stopped(),
                  "fresh inhibited feedback after the retained standstill endpoint")
    write_metrics(scenario.work, metrics)
    save_view(scenario.work, lawn, scenario.physical_trace)
    (scenario.work / "bounded-outing.json").write_text(json.dumps(stop, indent=2) + "\n")
    scenario.stop(recorder)


def run_case(map_path, work, backend, *, gui=False, use_fixture_start=False):
    raw = map_path.read_bytes()
    field = parse_json(raw)
    validate_document(field)
    revision_of(field)
    source_sha = hashlib.sha256(raw).hexdigest()
    expectations = map_path.with_name("expectations.json")
    minimum_area = 0.0
    pass_goal = None
    initial_pose = None
    if expectations.is_file():
        pinned = parse_json(expectations.read_bytes())
        if pinned.get("sha256") != source_sha:
            raise ValueError(f"{expectations.name} is pinned to different map bytes")
        if use_fixture_start and "drive_start_pose" in pinned:
            initial_pose = validated_initial_pose(pinned["drive_start_pose"])
        minimum_area = pinned.get("minimum_driven_cut_area_m2", 0.0)
        if type(minimum_area) not in (int, float) or not math.isfinite(minimum_area) or minimum_area < 0:
            raise ValueError("Invalid minimum_driven_cut_area_m2")
        if backend == "gazebo" and "gazebo_cut_passes" in pinned:
            pass_goal = pinned["gazebo_cut_passes"]
            if type(pass_goal) is not int or pass_goal < 1:
                raise ValueError("Invalid gazebo_cut_passes")
    if use_fixture_start and initial_pose is None:
        raise ValueError(f"The lawn test requires drive_start_pose in {expectations}")
    stock = Path(get_package_share_directory("openmower_bringup")) / "config" / "simulation.yaml"
    profile = runtime(yaml.safe_load(stock.read_text()), work / "data", plant_backend=backend)
    selection = select_area(field, profile, initial_pose)
    area, lawn, _, _, preview = selection
    start = preview["recorded_dock_pose"] if initial_pose is None else initial_pose
    save_view(work, lawn, [(*start, False)])
    plant = "Gazebo Jetty" if backend == "gazebo" else "fast"
    label = f"{map_path.parent.name} · {area['properties'].get('name') or area['id']} · V2 {plant}"
    scenario = Scenario(work, "v2", "openmower-v1-bridge", backend)
    completed = False
    try:
        drive(scenario, map_path, selection, profile, source_sha, minimum_area, pass_goal,
              gui=gui, initial_pose=initial_pose)
        completed = True
    finally:
        for child in reversed(scenario.children.copy()):
            scenario.stop(child)
        scenario.node.destroy_node()
        try:
            metrics = write_mission_report(work, scenario=label,
                                           outcome=BOUNDED_OUTCOME if completed else "Incomplete run")
        except Exception as error:
            if completed:
                raise
            print(f"Could not render incomplete mission in {work}: {error}", file=sys.stderr)
    if backend == "gazebo":
        check_launch_log(work / "bringup.log")
    assert metrics["bounded_cut_verified"], f"Missing recorded bounded cut or standstill evidence in {work}"
    assert metrics["observed_cut_area_m2"] and metrics["cutting_travel_m"] > 0.25, (
        f"No corroborated moving blade swath in {work}")
    physical = json.loads((work / "measured-clearance.json").read_text())
    physical["selected_lawn_covered_percent"] = 100 * metrics["observed_cut_area_m2"] / lawn.area
    write_metrics(work, physical)
    print(f"Verified driven cutting in {work}")


def publish_attempt(case, attempt):
    for name in ("mowing-path.png", "mowing-coverage.json", "measured-clearance.json"):
        source = attempt / name
        if source.is_file():
            with tempfile.NamedTemporaryFile(dir=case, delete=False) as latest:
                temporary = Path(latest.name)
                latest.write(source.read_bytes())
            temporary.replace(case / name)
        else:
            (case / name).unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    maps = parser.add_mutually_exclusive_group(required=True)
    maps.add_argument("--maps", type=Path, help="Directory containing one map.json per yard")
    maps.add_argument("--map", type=Path, help="Run a single saved map.json")
    parser.add_argument("--artifacts", type=Path, required=True)
    parser.add_argument("--backend", choices=("fast", "gazebo"), default="fast")
    parser.add_argument("--gui", action="store_true", help="Open Gazebo and keep a blocked mower visible at its dock")
    parser.add_argument("--use-fixture-start", action="store_true",
                        help="Run a separate lawn test at the single map's pinned drive_start_pose")
    args = parser.parse_args()
    if args.gui and args.backend != "gazebo":
        parser.error("--gui requires --backend gazebo")
    if args.use_fixture_start and not args.map:
        parser.error("--use-fixture-start requires one explicit --map")
    if args.gui:
        os.environ.setdefault("GZ_IP", "127.0.0.1")
    candidates = [args.map] if args.map else sorted(args.maps.glob("*/map.json"))
    paths = [path.absolute() for path in candidates if path.is_file()]
    if not paths:
        parser.error(f"No test map found at {args.map or args.maps / '*/map.json'}")
    failures = []
    rclpy.init()
    try:
        for path in paths:
            case = args.artifacts.resolve() / path.parent.name / "driven"
            case.mkdir(parents=True, exist_ok=True)
            work = Path(tempfile.mkdtemp(prefix="run-", dir=case))
            print(f"Testing {path.parent.name}. Artifacts in {work}", flush=True)
            try:
                run_case(path, work, args.backend, gui=args.gui, use_fixture_start=args.use_fixture_start)
            except (KeyboardInterrupt, ExternalShutdownException):
                print(f"Stopped the simulation. Partial results are in {work}.", file=sys.stderr)
                raise SystemExit(130) from None
            except Exception as error:
                failures.append(path.parent.name)
                print(f"{path.parent.name}: {error}", file=sys.stderr)
                measurement = work / "measured-clearance.json"
                partial = json.loads(measurement.read_text()) if measurement.is_file() else {}
                write_metrics(work, {**partial, "drive_error": str(error)})
            finally:
                publish_attempt(case, work)
            if args.gui and (case / "mowing-path.png").exists():
                print(f"View the run report in {case / 'mowing-path.png'}", flush=True)
    finally:
        rclpy.try_shutdown()
    if failures:
        sys.exit(f"Real-map driving qualification failed for {', '.join(failures)}")


if __name__ == "__main__":
    main()
