#!/usr/bin/env python3
"""Exercise a durable mowing job through either firmware wire and either closed-loop plant."""

import argparse
import json
import math
import os
from pathlib import Path
import shlex
import signal
import subprocess
import sys
import tempfile
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger
import yaml

from openmower_bringup.runtime import runtime
from openmower_interfaces.msg import (
    ActuatorCommand, GnssCourse, GnssHeading, HardwareStatus, HardwareTelemetry, LocalizationStatus, MissionState,
)
from openmower_interfaces.srv import DisplaceSimulation, MissionCommand, SetSimulationVoltage
from report_mission import write_mission_report
from ros_process import interrupt_process, start_process
from swept_footprint import blind_dock_sample, verify_outlines, verify_travel


#: Topic for heading derived from receiver displacement.
MEASURED_GNSS_HEADING = "/localization/comparison/gnss_heading"
#: Estimator observations that confirm use of a measured heading.
ACCEPTED_GNSS_HEADING = "/localization/comparison/accepted_gnss_heading"
#: Required measured coverage of the independent fill target.
FILL_MINIMUM_COVERAGE_PERCENT = 95.0


def area(name, kind, xmin, ymin, xmax, ymax):
    """Construct a rectangular yard feature in the saved map format."""
    corners = [(xmin, ymin), (xmax, ymin), (xmax, ymax), (xmin, ymax)]
    return {
        "id": name,
        "properties": {"name": name, "type": kind, "active": True},
        "outline": [{"x": x, "y": y} for x, y in corners],
    }


def prepare(work, firmware, *, outlines=False, multi_pass=False, gps_protocol="UBX",
            source_map=None, simulation=None, plant_backend="fast"):
    """Create a private mower configuration and map for the selected mission."""
    stock = Path(get_package_share_directory("openmower_bringup")) / "config"
    data = work / "data"
    data.mkdir(mode=0o700)
    config = yaml.safe_load((stock / "simulation.yaml").read_text())
    config["hardware"]["simulation_firmware"] = firmware
    config["firmware"]["services"]["gps"]["protocol"] = gps_protocol
    config["nodes"]["mission"].update(outline_count=int(outlines), skip_area_outline=not outlines,
                                      skip_obstacle_outlines=not outlines, skip_fill=outlines)
    if simulation is not None:
        config["nodes"]["simulation"] = simulation
    if gps_protocol == "NMEA" and not outlines:
        # Record the reference estimator's measured heading on the comparison topic.
        config["nodes"].setdefault("localization", {})["comparison_inputs"] = True
    # Include the FollowPath service exchanges and status in synthetic traces.
    navigation = Path(get_package_share_directory("openmower_navigation")) / "config" / "nav2.yaml"
    nav_params = yaml.safe_load(navigation.read_text())
    nav_params["controller_server"]["ros__parameters"]["introspection_mode"] = "contents"
    nav_overlay = work / "nav2.yaml"
    nav_overlay.write_text(yaml.safe_dump(nav_params))
    config["nodes"].setdefault("navigation", {})["params_file"] = str(nav_overlay)
    source = work / "mower.yaml"
    source.write_text(yaml.safe_dump(config))
    if source_map is not None:
        (data / "map.json").write_bytes(source_map.read_bytes())
        return source, data
    field = json.loads((stock / "simulation-map.json").read_text())
    # Leave space for a cutting lane after applying the rear-axle footprint's clearance.
    half_width = 0.87 if plant_backend == "gazebo" else 0.70
    field["areas"] = [
        area("cut", "mow", -2.6, -half_width, -0.35, half_width),
        area("access", "nav", -3.2, -1.3, 0.7, 1.3),
        area("raised-bed", "obstacle", -2.8, 0.9, -2.2, 1.5),
    ]
    if gps_protocol == "NMEA" and not outlines:
        # Give the resumed cut and the return to dock room to measure a straight
        # GNSS baseline with the production single-antenna heading thresholds.
        field["areas"][0] = area("cut", "mow", -4.25, -half_width, -0.35, half_width)
        field["areas"][1] = area("access", "nav", -4.8, -1.3, 0.7, 1.3)
    if outlines:
        # The physical flower bed is inside this lawn. Leave room to complete both
        # its interior outline and the exterior boundary at the measured footprint.
        field["areas"][0] = area("cut", "mow", -4.25, -1.5, -0.5, 2.85)
        field["areas"][0]["outline"][1:1] = [
            {"x": -2.0, "y": -1.5}, {"x": -1.4, "y": -1.15},
        ]
        field["areas"][1] = area("access", "nav", -4.8, -2.0, 0.7, 3.4)
    if multi_pass:
        field["areas"][0] = area("cut", "mow", -3.0, -1.4, -0.4, 0.65)
        field["areas"][1] = area("access", "nav", -3.6, -2.0, 0.7, 1.4)
        # Five parallel passes cross this marked interior. It is defined by the
        # fixture so a shortened plan cannot shrink the coverage denominator.
        target = {"bounds_m": [-2.25, -0.75, -1.15, 0.0], "minimum_coverage_percent": FILL_MINIMUM_COVERAGE_PERCENT}
        (work / "coverage-target.json").write_text(json.dumps(target) + "\n")
    (data / "map.json").write_text(json.dumps(field))
    return source, data


def child_pid(launch_pid, executable):
    """Select a process owned by this test's launch, even with other DDS domains."""
    children = [launch_pid]
    matches = []
    while children:
        pid = children.pop()
        try:
            proc = Path("/proc") / str(pid)
            if (proc / "exe").readlink().name == executable:
                matches.append(pid)
            children.extend(map(int, (proc / "task" / str(pid) / "children").read_text().split()))
        except (FileNotFoundError, ProcessLookupError):
            continue
    if len(matches) != 1:
        raise RuntimeError(f"Expected one supervised {executable} process, found {matches}")
    return matches[0]


def saved_progress(data):
    """Read job, plan, segment and confirmed sample from the checkpoint."""
    fields = shlex.split((data / "mission.checkpoint").read_text().splitlines()[1])
    return fields[0], fields[5], int(fields[10]), int(fields[11])


def stamp_ns(message):
    """Convert the ROS observation stamp to integer nanoseconds."""
    stamp = message.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def fixed_navsat(message):
    """Identify a qualified satellite position from the fix status and covariance."""
    return (message.status.status == NavSatStatus.STATUS_GBAS_FIX
            and message.position_covariance_type == NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
            and message.position_covariance[0] > 0)


def nmea_heading_evidence(bag, firmware, resumed_session, job_id):
    """Confirm displacement-based heading between job resumption and dock contact."""
    fix_topic, fix_type = (("/hardware/fix", NavSatFix) if firmware == "v1"
                           else ("/hardware/gnss_local", PoseWithCovarianceStamped))
    types = {
        "/mission/transitions": MissionState,
        "/hardware/status": HardwareStatus,
        "/hardware/gnss_course": GnssCourse,
        "/hardware/gnss_heading": GnssHeading,
        "/hardware/gnss_velocity": TwistWithCovarianceStamped,
        "/localization/status": LocalizationStatus,
        MEASURED_GNSS_HEADING: PoseWithCovarianceStamped,
        ACCEPTED_GNSS_HEADING: PoseWithCovarianceStamped,
        fix_topic: fix_type,
    }
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag), storage_id="mcap"), ConverterOptions("", ""))
    reader.set_filter(StorageFilter(topics=list(types)))
    samples = {topic: [] for topic in types}
    while reader.has_next():
        topic, serialized, _, _ = reader.read_next_ext()
        if topic in samples:
            samples[topic].append(deserialize_message(serialized, types[topic]))

    resumes = [stamp_ns(m) for m in samples["/mission/transitions"]
               if m.session_id == resumed_session and m.job_id == job_id
               and m.reason_code == "MOWING_AUTHORIZED" and m.request_id == "ci-resume"]
    assert len(resumes) == 1, ("Expected one recorded authorization in the restored session", resumes, bag)
    resume = resumes[0]
    contacts = [stamp_ns(m) for m in samples["/hardware/status"] if m.dock_contact and stamp_ns(m) > resume]
    assert contacts, ("No recorded dock contact after Resume", bag)
    contact = min(contacts)
    fixes = [stamp_ns(m) for m in samples[fix_topic]
             if (fixed_navsat(m) if firmware == "v1" else m.pose.covariance[0] > 0)
             and resume < stamp_ns(m) < contact]
    valid_status = [stamp_ns(m) for m in samples["/localization/status"]
                    if m.position_valid and m.heading_valid and m.odometry_valid and not m.dock_pose_valid
                    and resume < stamp_ns(m) < contact]
    assert len(set(fixes)) >= 2, ("Expected current RTK fixes after Resume and before dock contact", bag)
    assert not any(m.variance_rad2 > 0 for m in samples["/hardware/gnss_course"]), ("Receiver course", bag)
    assert not any(m.variance_rad2 > 0 for m in samples["/hardware/gnss_heading"]), ("Receiver yaw", bag)
    assert not any(max(m.twist.covariance[0], m.twist.covariance[7]) > 0
                   for m in samples["/hardware/gnss_velocity"]), ("Receiver velocity with covariance", bag)
    if firmware == "v2":
        assert not any(m.pose.covariance[35] > 0 for m in samples[fix_topic]), ("Receiver yaw", bag)

    measured = {stamp_ns(m): m.pose for m in samples[MEASURED_GNSS_HEADING] if resume < stamp_ns(m) < contact}
    accepted = [m for m in samples[ACCEPTED_GNSS_HEADING] if resume < stamp_ns(m) < contact]
    for heading in accepted:
        stamp = stamp_ns(heading)
        variance = heading.pose.covariance[35]
        if not 0 < variance < 0.09 or measured.get(stamp) != heading.pose:
            continue
        fix = min(fixes, key=lambda t: abs(t - stamp))
        # The comparison output converts the fix timestamp through floating-point seconds.
        if abs(fix - stamp) > 1_000:
            continue
        # Require a usable pose within the reference estimator's motion freshness window.
        status = min((t for t in valid_status if stamp <= t <= stamp + 150_000_000), default=None)
        if status is not None:
            return {"resume_stamp_ns": resume, "dock_contact_stamp_ns": contact,
                    "accepted_gnss_heading_stamp_ns": stamp,
                    "accepted_gnss_heading_variance_rad2": variance,
                    "matched_rtk_fix_stamp_ns": fix, "undocked_localization_valid_stamp_ns": status}
    raise AssertionError(f"No accepted GNSS-displacement heading with valid localization before dock contact. "
                         f"After Resume, recorded {len(accepted)} accepted headings, {len(measured)} "
                         f"measured headings, {len(fixes)} RTK fixes and "
                         f"{len(valid_status)} usable localization statuses in that interval. Inspect {bag}.")


class Scenario:
    """Manage the ROS graph, simulator processes and recorded evidence for one outing."""

    def __init__(self, work, firmware, bridge, backend, outlines=False, gps_protocol="UBX", multi_pass=False):
        """Connect a mission observer to the selected plant and firmware profile."""
        self.work = work
        self.firmware = firmware
        self.bridge = bridge
        self.backend = backend
        self.outlines = outlines
        self.multi_pass = multi_pass
        self.gps_protocol = gps_protocol
        self.children = []
        self.viewer = None
        self.node = rclpy.create_node("mission_roundtrip_observer")
        self.state = self.hardware = self.output = self.pose = None
        self.localization = None
        self.telemetry = self.movement_allowed = self.active_plan = None
        self.observed_counts = {}
        self.fixed_positions = 0
        self.receiver_directions = 0
        self.transitions = []
        self.motion = None
        self.motion_permits = 0
        self.physical_trace = []
        self.blind_dock_samples = []
        self.truth_stamp_ns = 0
        self.broker_connected = False
        snapshots = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for kind, topic, attr, qos in [
            (MissionState, "mission/state", "state", snapshots),
            (HardwareStatus, "hardware/status", "hardware", qos_profile_sensor_data),
            (HardwareTelemetry, "hardware/telemetry", "telemetry", qos_profile_sensor_data),
            (PoseWithCovarianceStamped, "localization/pose", "pose", qos_profile_sensor_data),
            (LocalizationStatus, "localization/status", "localization", qos_profile_sensor_data),
        ]:
            self.node.create_subscription(kind, topic, lambda m, key=attr: self.observe(key, m), qos)
        self.node.create_subscription(ActuatorCommand, "hardware/command", self.actuator_command, 10)
        self.node.create_subscription(MissionState, "mission/transitions", self.transitions.append, 128)
        self.node.create_subscription(String, "gateway/status", self.gateway_status, snapshots)
        self.node.create_subscription(String, "mission/active_plan", self.on_plan, snapshots)
        self.node.create_subscription(Bool, "simulation/movement_allowed",
                                      lambda m: setattr(self, "movement_allowed", m.data), snapshots)
        self.node.create_subscription(Odometry, "simulation/observed_odom", self.physical_pose, 30)
        if firmware == "v1":
            self.node.create_subscription(NavSatFix, "hardware/fix", self.on_fix, qos_profile_sensor_data)
            self.node.create_subscription(GnssCourse, "hardware/gnss_course", self.on_course, qos_profile_sensor_data)
        else:
            self.node.create_subscription(PoseWithCovarianceStamped, "hardware/gnss_local",
                                          self.on_local_gnss, qos_profile_sensor_data)
        self.command = self.node.create_client(MissionCommand, "mission/command")
        self.trip = self.node.create_client(SetBool, "simulation/stop")

    def on_plan(self, message):
        """Retain the latest nonempty plan for comparison with completed passes."""
        plan = json.loads(message.data)
        if plan.get("segments"):
            self.active_plan = plan

    def observe(self, key, message):
        """Cache the latest message and count arrivals for this observation."""
        setattr(self, key, message)
        self.observed_counts[key] = self.observed_counts.get(key, 0) + 1

    def on_fix(self, message):
        """Count qualified absolute GNSS positions during the mission."""
        if fixed_navsat(message):
            self.fixed_positions += 1

    def on_course(self, message):
        """Count usable receiver course samples while the mower moves."""
        if message.speed_mps > 0.1 and message.variance_rad2 > 0:
            self.receiver_directions += 1

    def on_local_gnss(self, message):
        """Count local receiver positions and any associated heading observations."""
        if message.pose.covariance[0] > 0:
            self.fixed_positions += 1
            if message.pose.covariance[35] > 0:
                self.receiver_directions += 1

    def gateway_status(self, message):
        """Track the gateway's connection to the local MQTT broker."""
        self.broker_connected = json.loads(message.data).get("local_connected") is True

    def actuator_command(self, message):
        """Count permits that could enable drive or blade power."""
        self.output = message
        if message.enable_drive or message.enable_blade:
            self.motion_permits += 1

    def physical_pose(self, message):
        """Pair chassis motion with blade and direct-dock observations at each pose."""
        self.truth_stamp_ns = stamp_ns(message)
        twist = message.twist.twist
        self.motion = (time.monotonic(), abs(twist.linear.x), abs(twist.angular.z))
        p = message.pose.pose
        q = p.orientation
        angle = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        spinning = bool(
            self.hardware and self.hardware.blade_feedback_valid and abs(self.hardware.blade_rpm) > 1
        )
        self.physical_trace.append((p.position.x, p.position.y, angle, spinning))
        self.blind_dock_samples.append(blind_dock_sample(self.state, self.hardware, self.truth_stamp_ns))

    def measured_rest(self):
        """Require recent chassis standstill and measured blade rest."""
        return (
            self.hardware and self.hardware.online and self.hardware.blade_feedback_valid
            and abs(self.hardware.blade_rpm) < 1
            and self.motion and time.monotonic() - self.motion[0] < 1.0
            and self.motion[1] < 0.01 and self.motion[2] < 0.03
        )

    def actuators_stopped(self):
        """Check disabled command outputs as well as observed standstill."""
        return self.output and not self.output.enable_drive and not self.output.enable_blade and self.measured_rest()

    def check_navigation_clock(self):
        """Verify the controller uses simulated time only for the Gazebo backend."""
        client = self.node.create_client(GetParameters, "controller_server/get_parameters")
        self.wait(client.service_is_ready, "navigation clock parameter service")
        reply = client.call_async(GetParameters.Request(names=["use_sim_time"]))
        self.wait(reply.done, "navigation clock parameter")
        assert reply.result().values[0].bool_value == (self.backend == "gazebo")
        self.node.destroy_client(client)

    def wait_for_navigation(self):
        """Wait for active controller and behavior tree lifecycle states."""
        for name in ("controller_server", "bt_navigator"):
            client = self.node.create_client(GetState, name + "/get_state")
            self.wait(client.service_is_ready, name + " lifecycle service", 30)
            deadline = time.monotonic() + 30
            while time.monotonic() < deadline:
                reply = client.call_async(GetState.Request())
                self.wait(reply.done, name + " lifecycle state")
                if reply.result().current_state.label == "active":
                    break
                time.sleep(0.1)
            else:
                raise RuntimeError(f"{name} did not become active")

    def launch(self, name, args):
        """Start a logged child and register it for scenario cleanup."""
        with (self.work / (name + ".log")).open("wb") as log:
            proc = start_process(args, log)
        self.children.append(proc)
        return proc

    def stop(self, proc):
        """Shut down a child and remove it from the active process list."""
        if proc.poll() is None:
            interrupt_process(proc)
            try:
                proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait(timeout=3)
        self.children.remove(proc)

    def wait(self, test, what, timeout=15):
        """Process observations until a condition holds or report the last known state."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            for child in self.children:
                status = child.poll()
                if status is not None and (child is not self.viewer or status != 0):
                    command = " ".join(child.args[:2])
                    raise RuntimeError(f"{command} exited with status {status} while waiting for {what}. "
                                       f"Inspect the logs in {self.work}.")
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if test():
                return
        detail = (self.state.state, self.state.reason_code, self.state.detail) if self.state else "no state"
        raise RuntimeError(f"Timed out waiting for {what}. Last observation {detail}. Logs in {self.work}")

    def send(self, command, seq, argument=""):
        """Wait for an allowed command and require mission acceptance."""
        self.wait(
            lambda: self.state and command in self.state.allowed_commands and self.command.service_is_ready(),
            command,
        )
        req = MissionCommand.Request()
        req.command, req.request_id, req.argument = command, f"ci-{seq}", argument
        future = self.command.call_async(req)
        self.wait(future.done, command + " reply")
        assert future.result().accepted, future.result().message

    def emergency(self, active):
        """Set or clear the simulated hardware stop input."""
        self.wait(self.trip.service_is_ready, "emergency injector")
        req = SetBool.Request(data=active)
        future = self.trip.call_async(req)
        self.wait(future.done, "injection reply")
        assert future.result().success

    def check_simulator_controls(self):
        """Exercise fault, voltage and placement controls after the measured outing."""
        def inject(service, name, request):
            """Call one simulator service and return its reply."""
            client = self.node.create_client(service, f"simulation/{name}")
            self.wait(client.service_is_ready, name)
            future = client.call_async(request)
            self.wait(future.done, name + " reply")
            return future.result()

        assert self.movement_allowed
        for stuck in (True, False):
            assert inject(SetBool, "stuck", SetBool.Request(data=stuck)).success
            self.wait(lambda: self.movement_allowed is not stuck, "observed wheel availability")
        for volts in (24.5, 28.4):
            assert inject(SetSimulationVoltage, "set_battery_voltage",
                          SetSimulationVoltage.Request(voltage=volts)).success
            field = "battery_voltage_adc" if self.firmware == "v1" else "battery_voltage"
            self.wait(lambda: self.telemetry and abs(getattr(self.telemetry.charger, field) - volts) < 0.1,
                      "battery voltage measured through firmware")
        assert not inject(SetSimulationVoltage, "set_battery_voltage",
                          SetSimulationVoltage.Request(voltage=float("nan"))).success
        x, y = self.physical_trace[-1][:2]
        assert inject(DisplaceSimulation, "displace",
                      DisplaceSimulation.Request(dx=-0.5, dy=0.16, dheading=0.12)).success
        self.wait(lambda: math.dist(self.physical_trace[-1][:2], (x - 0.5, y + 0.16)) < 0.04
                  and not self.hardware.dock_contact, "displaced chassis and open dock contact")
        assert inject(Trigger, "move_to_dock", Trigger.Request()).success
        self.wait(lambda: self.hardware.dock_contact and self.hardware.charging
                  and math.hypot(*self.physical_trace[-1][:2]) < 0.08, "physical dock placement and charging")

    def launch_graph(self, source, data, *, simulation_yard="synthetic"):
        """Start the mission recorder and bringup with the selected yard and firmware."""
        verify_nmea_heading = self.gps_protocol == "NMEA" and not self.outlines
        bag = self.work / "mission-trace"
        recorder = self.launch(
            "recorder",
            [
                "ros2",
                "bag",
                "record",
                "-s",
                "mcap",
                "-o",
                str(bag),
                "--disable-keyboard-controls",
                *(["--use-sim-time"] if self.backend == "gazebo" else []),
                "-b",
                "16777216",
                "--max-bag-files",
                "6" if self.outlines or self.multi_pass else "3",
                "--include-hidden-topics",
                "--topics",
                "/mission/state",
                "/mission/transitions",
                "/mission/active_plan",
                "/navigate_to_pose/_action/status",
                "/navigate_to_pose/_action/feedback",
                "/follow_path/_action/feedback",
                "/follow_path/_action/status",
                "/follow_path/_action/send_goal/_service_event",
                "/follow_path/_action/get_result/_service_event",
                "/follow_path/_action/cancel_goal/_service_event",
                "/hardware/status",
                "/hardware/command",
                "/localization/pose",
                "/simulation/observed_odom",
                "/localization/status",
                "/hardware/twist",
                "/hardware/imu",
                *(["/hardware/fix"] if self.firmware == "v1" else ["/hardware/gnss_local"]),
                *(["/hardware/gnss_course"] if self.firmware == "v1" or verify_nmea_heading else []),
                *([MEASURED_GNSS_HEADING, ACCEPTED_GNSS_HEADING, "/hardware/gnss_heading", "/hardware/gnss_velocity"]
                  if verify_nmea_heading else []),
                *(["/clock"] if self.backend == "gazebo" else []),
            ],
        )
        bringup = self.launch(
            "bringup",
            [
                "ros2",
                "launch",
                "openmower_bringup",
                "mower.launch.py",
                f"config:={source}",
                f"data_dir:={data}",
                "start_sim_broker:=true",
                f"simulation_firmware:={self.firmware}",
                f"plant_backend:={self.backend}",
                *([f"simulation_yard:={simulation_yard}"] if self.backend == "gazebo" else []),
                f"v1_bridge_binary:={self.bridge}",
            ],
        )
        return recorder, bringup

    def run(self):
        """Interrupt a cut, restart the mission and verify resumed progress through docking."""
        source, data = prepare(self.work, self.firmware, outlines=self.outlines, multi_pass=self.multi_pass,
                               gps_protocol=self.gps_protocol, plant_backend=self.backend)
        verify_nmea_heading = self.gps_protocol == "NMEA" and not self.outlines
        bag = self.work / "mission-trace"
        recorder, bringup = self.launch_graph(source, data)
        self.wait(
            lambda: self.hardware and self.hardware.online and self.hardware.charging and self.pose,
            "contact and pose",
            40,
        )
        self.emergency(True)
        self.wait(
            lambda: self.state and self.state.state == "Emergency" and self.hardware.emergency_active,
            "physical stop",
        )
        self.emergency(False)
        self.wait(
            lambda: self.hardware.emergency_known and not self.hardware.emergency_active,
            "cause cleared on the firmware wire",
        )
        self.send("AcknowledgeEmergency", "ack")
        self.wait(
            lambda: self.state.state == "Docked" and not self.hardware.emergency_latched,
            "one acknowledgement",
        )
        assert self.output and not self.output.enable_drive and not self.output.enable_blade
        self.wait_for_navigation()
        self.check_navigation_clock()
        self.wait(lambda: self.broker_connected, "local app broker ready")
        self.send("StartMowing", "start")
        self.wait(
            lambda: self.state.state == "Cutting" and self.state.confirmed_index >= 2, "verified cut", 100
        )
        assert self.hardware.blade_feedback_valid and abs(self.hardware.blade_rpm) > 1200
        energized = not self.outlines and (self.firmware, self.backend) in {("v2", "fast"), ("v1", "gazebo")}
        if energized:
            self.wait(lambda: self.state.state == "Cutting" and self.output.enable_drive and self.output.enable_blade
                      and self.hardware.blade_feedback_valid and abs(self.hardware.blade_rpm) > 1200
                      and self.motion[1] > 0.05 and saved_progress(data)[3] >= 2,
                      "moving chassis, powered blade and durable confirmed sample", 70)
        else:
            self.send("Pause", "pause")
            self.wait(lambda: self.state.state == "Paused" and "Resume" in self.state.allowed_commands
                      and self.actuators_stopped(), "stopped wheels and blade, terminal goal")
        saved = self.state
        crash = {"during_cut": energized, "chassis_speed_mps": self.motion[1], "measured_rpm": self.hardware.blade_rpm}
        old_pid = child_pid(bringup.pid, "mission_node")
        killed_at = time.monotonic()
        observed_hardware = self.observed_counts["hardware"]
        os.kill(old_pid, signal.SIGKILL)
        # Comms must stop the plant on permit expiry, while mission is still dead.
        self.wait(lambda: not Path(f"/proc/{old_pid}").exists() and self.measured_rest()
                  and self.observed_counts["hardware"] >= observed_hardware + 2,
                  "new measured standstill before the two-second supervisor respawn", 1.95)
        assert self.state.session_id == saved.session_id
        crash["time_to_observed_rest_s"] = time.monotonic() - killed_at
        progress = saved_progress(data)
        assert progress[:2] == (saved.job_id, saved.plan_id) and progress[3] >= 2, progress
        crash["durable_confirmed_sample"] = progress[3]
        permits_before_restart = self.motion_permits
        self.wait(
            lambda: self.state.session_id != saved.session_id
            and (self.state.state == "Emergency"
                 or (self.state.state == "Paused" and "Resume" in self.state.allowed_commands)),
            "restored checkpoint or guarded hardware rediscovery",
        )
        if self.state.state == "Emergency":
            assert self.state.reason_code == "HARDWARE_STATUS_UNKNOWN", self.state.reason_code
            self.wait(
                lambda: self.hardware.emergency_known and not self.hardware.emergency_active
                and "AcknowledgeEmergency" in self.state.allowed_commands and self.actuators_stopped(),
                "cleared hardware cause and stopped actuators after mission restart",
            )
            self.send("AcknowledgeEmergency", "restart-ack")
            print("Acknowledged the hardware rediscovery stop after confirming rest.", flush=True)
        self.wait(
            lambda: self.state.state == "Paused" and "Resume" in self.state.allowed_commands
            and not self.hardware.emergency_latched and self.actuators_stopped(),
            "restored checkpoint and stopped actuators before explicit Resume",
        )
        assert (self.state.job_id, self.state.plan_id, self.state.segment_index, self.state.confirmed_index) == progress
        assert self.motion_permits == permits_before_restart
        if self.firmware == "v2" and not self.outlines:
            os.kill(child_pid(bringup.pid, "navigation_host"), signal.SIGKILL)
            self.wait(lambda: not self.state.navigation_ready, "navigation host loss")
            self.wait(lambda: self.state.navigation_ready and "Resume" in self.state.allowed_commands,
                      "supervised Nav2 lifecycle restart", 50)
            self.check_navigation_clock()
            assert self.actuators_stopped() and self.motion_permits == permits_before_restart
        restored_revision = self.state.revision
        restored_session = self.state.session_id
        self.send("Resume", "resume")
        def completed():
            """Look for a verified completion transition belonging to the restored job."""
            if self.state.session_id != saved.session_id and self.state.revision > restored_revision:
                if self.state.state in ("Paused", "Emergency"):
                    localization = self.localization.fault_code if self.localization else "no status"
                    raise RuntimeError(f"Job stopped at sample {self.state.confirmed_index}: "
                                       f"{self.state.reason_code} {self.state.detail} "
                                       f"Localization reported {localization or 'no fault'}. Logs in {self.work}")
            return any(t.reason_code == "JOB_VERIFIED_COMPLETE" and t.job_id == saved.job_id
                       for t in self.transitions)

        self.wait(completed, "verified whole job", 400 if self.outlines or self.multi_pass else 120)
        self.wait(
            lambda: self.state.state == "Docked"
            and self.hardware.dock_contact
            and self.hardware.charging
            and self.state.reason_code == "DOCK_CHARGING_CONFIRMED",
            "return and measured charging",
            100,
        )
        assert not self.output.enable_blade and abs(self.hardware.blade_rpm) < 1
        field = json.loads((data / "map.json").read_text())
        profile = yaml.safe_load(source.read_text())
        params = runtime(profile, data, plant_backend=self.backend)
        metrics = verify_travel(
            self.physical_trace, field, json.loads(params["navigation"]["footprint"]),
            profile["nodes"]["mission"]["cut_width"] / 2,
        )
        metrics["mission_process_loss"] = crash
        # Both simulated NMEA receivers supply position alone. The UBX V1 receiver
        # measures course during motion and the UBX V2 receiver supplies vehicle yaw.
        assert self.fixed_positions > 0, "No qualified GNSS position reached the mission graph."
        assert (self.receiver_directions > 0) == (self.gps_protocol == "UBX"), (
            self.firmware, self.gps_protocol, self.receiver_directions
        )
        metrics["gps_protocol"] = self.gps_protocol
        metrics["qualified_gnss_positions"] = self.fixed_positions
        metrics["receiver_direction_observations"] = self.receiver_directions
        assert self.active_plan and self.active_plan["plan_id"] == saved.plan_id
        planned = {i for i, segment in enumerate(self.active_plan["segments"]) if segment["kind"] == "cut"}
        verified = {t.segment_index for t in self.transitions
                    if t.reason_code == "SEGMENT_CUT" and (t.job_id, t.plan_id) == (saved.job_id, saved.plan_id)}
        assert planned and planned == verified, (planned, verified)
        if self.multi_pass:
            assert len(verified) >= 5, f"Expected five cutting passes, verified {len(verified)}"
        if self.outlines:
            metrics.update(verify_outlines(self.physical_trace, field))
        self.check_simulator_controls()
        self.stop(recorder)
        metadata = yaml.safe_load((bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
        counts = {
            row["topic_metadata"]["name"]: row["message_count"]
            for row in metadata["topics_with_message_count"]
        }
        assert counts.get("/mission/transitions", 0) > 0 and counts.get("/hardware/status", 0) > 0, counts
        if verify_nmea_heading:
            metrics["nmea_heading_after_resume"] = nmea_heading_evidence(bag, self.firmware, restored_session, saved.job_id)
        (self.work / "measured-clearance.json").write_text(json.dumps(metrics, indent=2) + "\n")
        print(
            f"Job completed after mission restart at confirmed sample {progress[3]}. Dock charge verified."
        )


def main():
    """Run a round trip and write the measured path and coverage report."""
    parser = argparse.ArgumentParser()
    parser.add_argument("--artifacts", type=Path, required=True)
    parser.add_argument("--firmware", choices=("v1", "v2"), default="v2")
    parser.add_argument("--bridge", default="openmower-v1-bridge")
    parser.add_argument("--backend", choices=("fast", "gazebo"), default="fast")
    parser.add_argument("--gps-protocol", choices=("UBX", "NMEA"), default="UBX",
                        help="Receiver protocol in the central mower configuration")
    patterns = parser.add_mutually_exclusive_group()
    patterns.add_argument("--outlines", action="store_true", help="Mow both sides of a lawn with an interior exclusion")
    patterns.add_argument("--multi-pass", action="store_true", help="Mow a lawn with a measured five-pass interior")
    args = parser.parse_args()
    args.artifacts.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    work = Path(tempfile.mkdtemp(prefix=f"{args.firmware}-{args.backend}-", dir=args.artifacts))
    print(f"Mission artifacts in {work}", flush=True)
    pattern = "Mowing and recovery"
    if args.outlines:
        pattern = "Boundary and obstacle outlines"
    elif args.multi_pass:
        pattern = "Multi-pass fill"
    plant = "Gazebo Jetty" if args.backend == "gazebo" else "Fast plant"
    label = f"{args.firmware.upper()} · {plant} · {args.gps_protocol} · {pattern}"
    scenario = Scenario(work, args.firmware, args.bridge, args.backend, args.outlines, args.gps_protocol, args.multi_pass)
    completed = False
    try:
        scenario.run()
        completed = True
    finally:
        for child in reversed(scenario.children.copy()):
            scenario.stop(child)
        scenario.node.destroy_node()
        rclpy.shutdown()
        # A partial plot can explain a failed assertion. Keep the original error
        # when the recorder itself failed or the bag could not be finalized.
        try:
            outcome = "Mission completed" if completed else "Incomplete run"
            report = write_mission_report(work, scenario=label, outcome=outcome)
        except Exception as error:
            if completed:
                raise
            print(f"Could not render the incomplete mission in {work}: {error}", file=sys.stderr)

    assert report["evidence_status"] == "complete", (
        f"Incomplete measurement of this mowing run: {report['evidence_notes']}. See {work / 'mowing-coverage.json'}")
    assert report["planned_cut_area_m2"] and report["observed_cut_area_m2"], (
        f"Missing the accepted plan or measured cut swath in {work / 'mowing-coverage.json'}")
    if args.multi_pass:
        # With the 22 cm deck and 18 cm spacing, missing one pass leaves more
        # than 5% of the fixed test interior untouched.
        area = report["target_area_m2"]
        assert area is not None and math.isclose(area, 0.825), f"The fixed 0.825 m² target changed to {area}"
        coverage = report["target_cut_percent"]
        assert coverage is not None and coverage >= FILL_MINIMUM_COVERAGE_PERCENT, (
            f"Expected at least {FILL_MINIMUM_COVERAGE_PERCENT:g}% of the marked interior to be cut, "
            f"measured {coverage}% in {work}")
    print(f"Driven path and coverage: {work / 'mowing-path.png'}")


if __name__ == "__main__":
    main()
