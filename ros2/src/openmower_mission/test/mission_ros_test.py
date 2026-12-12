"""Exercise the mission executable against ROS action servers and a simulated command receiver."""

import argparse
import json
import math
import re
import signal
from pathlib import Path
import subprocess
import tempfile
import threading
import time
from contextlib import contextmanager

from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TwistStamped
from nav2_msgs.action import FollowPath, NavigateToPose
from openmower_interfaces.action import PlanCoverage
from openmower_interfaces.msg import ActuatorCommand, CoverageSegment, HardwareStatus, LocalizationStatus, MissionState
from openmower_interfaces.srv import AcknowledgeEmergency, GetMap, MissionCommand, SaveMap
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.service_introspection import ServiceIntrospectionState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger


def until(predicate, description, timeout=15):
    """Poll until the predicate returns a value or the named check times out."""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if result := predicate():
            return result
        time.sleep(0.01)
    raise AssertionError(f"Timed out waiting for {description}")


class Fixture(Node):
    """Simulate the mission controller's ROS peers and expose observations to each scenario."""

    dock = -0.5
    approach = -0.9
    samples = [-0.25, 0.0, 0.25, 0.5]

    def __init__(self):
        """Connect the mission to simulated hardware, navigation, map and coverage services."""
        super().__init__("mission_ros_test")
        self.x = self.dock
        self.y = 0.0
        self.position_accuracy = 0.02
        self.position_variance = 0.0
        self.last = time.monotonic()
        self._permit = (ActuatorCommand(), 0.0)
        self.state = MissionState()
        self.events = []
        self.feedback_available = True
        self.blade_reversible = False
        self.gnss_enabled = True
        self.dock_heading_available = True
        self.gated_dock_heading_available = True
        self.stop_dock_charging = False
        self.charging_lost_before_motion = threading.Event()
        self.hold_undock_velocity = False
        self.undock_velocity_held = threading.Event()
        self.release_undock_velocity = threading.Event()
        self.navigation_active = False
        self.emergency_active = True
        self.emergency_latched = True
        self.cut_starts = []
        self.enabled_blade_count = 0
        self.enabled_drive_count = 0
        self.manual_request = None
        self.allow_follow = threading.Event()
        self.follow_request_arrived = threading.Event()
        self.block_follow = False
        self.block_follow_controller = "FollowPath"
        self.allow_cancel_completion = threading.Event()
        self.allow_cancel_completion.set()
        self.release_unrelated = threading.Event()
        self.cancelled_uuids = []
        self.cancel_requests = {}
        self.cancel_responses = []
        self.goal_states = {}
        self.publish_hardware = True
        self.publish_pose = True
        self.hardware_link = ("test-hardware", True)
        self.battery_full = True
        self.dock_contact_override = None
        self.saved_map = None
        group = ReentrantCallbackGroup()
        self.io = (
            self.create_subscription(ActuatorCommand, "hardware/command", self.receive, 10),
            self.create_subscription(MissionState, "mission/state", self.receive_state, 10),
            self.create_subscription(MissionState, "mission/transitions", self.events.append, 100),
            self.create_subscription(Bool, "localization/use_gnss", self.set_gnss,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
        )
        hardware_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.hardware_pub = self.create_publisher(HardwareStatus, "hardware/status", hardware_qos)
        self.localization_pub = self.create_publisher(LocalizationStatus, "localization/status", 5)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, "localization/pose", qos_profile_sensor_data)
        self.velocity_pub = self.create_publisher(TwistStamped, "cmd_vel", qos_profile_sensor_data)
        self.command_client = self.create_client(MissionCommand, "mission/command")
        self.follow_client = ActionClient(self, FollowPath, "follow_path", callback_group=group)
        self.manual_pub = self.create_publisher(TwistStamped, "cmd_vel_manual", qos_profile_sensor_data)
        self.fixture_services = (
            self.create_service(Trigger, "lifecycle_manager_navigation/is_active", self.nav_ready, callback_group=group),
            self.create_service(GetMap, "map/get", self.get_map, callback_group=group),
            self.create_service(SaveMap, "map/save", self.save_map, callback_group=group),
            self.create_service(AcknowledgeEmergency, "hardware/acknowledge", self.acknowledge, callback_group=group),
        )
        self.servers = [
            ActionServer(self, kind, name, execute, callback_group=group,
                         goal_callback=self.follow_goal if kind is FollowPath else None,
                         cancel_callback=self.cancel_goal)
            for kind, name, execute in (
                (NavigateToPose, "navigate_to_pose", self.navigate),
                (FollowPath, "follow_path", self.follow),
                (PlanCoverage, "coverage/plan", self.coverage),
            )
        ]
        self.servers[1].configure_introspection(self.get_clock(), QoSProfile(depth=30),
                                                ServiceIntrospectionState.CONTENTS)
        self.action_observers = (
            self.create_subscription(CancelGoal.Event, "follow_path/_action/cancel_goal/_service_event",
                                     self.receive_cancel_event, 30),
            self.create_subscription(GoalStatusArray, "follow_path/_action/status", self.receive_goal_status,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
        )
        # A blocked test action response must not stall the independent firmware
        # or its watchdog while the mission process is killed and restarted.
        self.finish_plant = threading.Event()

    def run_plant(self):
        """Update the plant on a separate timer until the fixture shuts down."""
        while not self.finish_plant.wait(.025):
            self.plant()

    def receive_cancel_event(self, message):
        """Correlate cancellation requests and replies by client and sequence number."""
        key = (bytes(message.info.client_gid), message.info.sequence_number)
        if message.request:
            self.cancel_requests[key] = bytes(message.request[0].goal_info.goal_id.uuid).hex()
        if message.response and key in self.cancel_requests:
            uuid = self.cancel_requests.pop(key)
            self.cancel_responses.append((uuid, message.response[0].return_code))

    def receive_goal_status(self, message):
        """Track the latest action status for each goal UUID."""
        for status in message.status_list:
            self.goal_states[bytes(status.goal_info.goal_id.uuid).hex()] = status.status

    def cancel_goal(self, goal):
        """Record which goal the mission requested to cancel."""
        self.cancelled_uuids.append(bytes(goal.goal_id.uuid).hex())
        return CancelResponse.ACCEPT

    def follow_goal(self, goal):
        """Control when the path server accepts an incoming goal."""
        if self.block_follow and goal.controller_id == self.block_follow_controller:
            self.follow_request_arrived.set()
            if not self.allow_follow.wait(timeout=22):
                return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    @property
    def output(self):
        """Return the most recently received actuator permit."""
        return self._permit[0]

    def receive(self, message):
        """Timestamp each permit and count every drive and blade authorization."""
        self._permit = (message, time.monotonic())
        self.enabled_blade_count += message.enable_blade
        self.enabled_drive_count += message.enable_drive

    def nav_ready(self, _, response):
        """Report the fixture's lifecycle state to the navigation readiness check."""
        response.success = self.navigation_active
        return response

    def set_gnss(self, message):
        """Track receiver enable requests from the mission."""
        self.gnss_enabled = message.data

    def receive_state(self, message):
        """Store the newest mission snapshot for asynchronous checks."""
        self.state = message

    def message_stamp(self):
        """Return an observation stamp in the fixture's clock domain."""
        return self.get_clock().now().to_msg()

    def pose(self, x, stamp=None):
        """Build a stamped fixture pose at the requested longitudinal position."""
        msg = PoseStamped()
        msg.header.stamp = stamp if stamp is not None else self.message_stamp()
        msg.header.frame_id = "map"
        msg.pose.position.x = x
        msg.pose.position.y = self.y
        msg.pose.orientation.w = 1.0
        return msg

    def plant(self):
        """Advance motion from fresh permits and publish synchronized sensor observations."""
        output, received = self._permit
        current = time.monotonic()
        active = current - received < 0.2 and not self.emergency_active and not self.emergency_latched
        if active and output.enable_drive:
            self.x += min(0.04, current - self.last) * output.twist.linear.x
        self.last = current
        pose = self.pose(self.x)
        location = PoseWithCovarianceStamped()
        location.header = pose.header
        location.pose.pose = pose.pose
        location.pose.covariance[0] = location.pose.covariance[7] = self.position_variance
        if self.publish_pose:
            self.pose_pub.publish(location)
        dock_contact = abs(self.x - self.dock) < 0.024
        if self.dock_contact_override is not None:
            dock_contact = self.dock_contact_override
        charging = dock_contact and not self.stop_dock_charging
        heading_valid = self.gnss_enabled
        if dock_contact:
            heading_valid = self.dock_heading_available and (
                self.gnss_enabled or self.gated_dock_heading_available
            )
        status = LocalizationStatus(position_accuracy=self.position_accuracy, position_valid=self.gnss_enabled,
                                    heading_valid=heading_valid,
                                    odometry_valid=True, dock_pose_valid=charging, gnss_enabled=self.gnss_enabled)
        status.header = location.header
        self.localization_pub.publish(status)
        session_id, online = self.hardware_link
        hardware = HardwareStatus(session_id=session_id, profile="test", online=online, emergency_known=True,
                                  emergency_active=self.emergency_active, emergency_latched=self.emergency_latched,
                                  drive_ready=True, blade_power_available=True, blade_feedback_valid=self.feedback_available,
                                  blade_reversible=self.blade_reversible,
                                  blade_rpm=self.measured_blade_rpm(output, active),
                                  dock_contact=dock_contact, charging=charging, battery_full=dock_contact and self.battery_full)
        hardware.header.stamp = pose.header.stamp
        self.blade_evidence(hardware, output, active)
        if self.publish_hardware:
            self.hardware_pub.publish(hardware)
            if dock_contact and not charging and not output.enable_drive:
                self.charging_lost_before_motion.set()
        if self.manual_request is not None:
            self.velocity(self.manual_request, manual=True)

    def blade_evidence(self, hardware, output, active):
        """Correlate measured blade status with the active permit and request ID."""
        if not active or not hardware.blade_feedback_valid or output.session_id != hardware.session_id:
            return
        hardware.blade_request_id = output.blade_request_id
        if output.enable_blade:
            if hardware.fault_code == "HARDWARE_BLADE_DIRECTION_WAIT":
                hardware.blade_request_state = HardwareStatus.BLADE_DIRECTION_WAIT
            else:
                hardware.blade_request_state = HardwareStatus.BLADE_POWER_SENT
                hardware.blade_rpm_after_power = True
        elif abs(hardware.blade_rpm) < 1:
            hardware.blade_request_state = HardwareStatus.BLADE_REST_CONFIRMED

    def measured_blade_rpm(self, output, active):
        """Return signed rotor speed only for an active, powered request."""
        return (-950.0 if output.reverse_blade else 950.0) if active and output.enable_blade else 0.0

    def get_map(self, _request, reply):
        """Provide the fixture lawn and dock with a known map revision."""
        reply.success = True
        if self.saved_map is not None:
            reply.revision, reply.map_json = self.saved_map
            return reply
        reply.revision = "fixture-map-v1"
        outline = [{"x": x, "y": y} for x, y in [(-2, -2), (2, -2), (2, 2), (-2, 2)]]
        reply.map_json = json.dumps({
            "areas": [{"id": "lawn", "properties": {"type": "mow"}, "outline": outline}],
            "docking_stations": [{"id": "dock", "position": {"x": self.dock, "y": 0.0},
                                  "approach_position": {"x": self.approach, "y": 0.0}, "heading": 0.0}],
        })
        return reply

    def save_map(self, request, reply):
        """Record a map update only when its base revision matches."""
        reply.success = request.expected_revision == "fixture-map-v1" and self.saved_map is None
        if reply.success:
            reply.revision = "fixture-map-v2"
            self.saved_map = (reply.revision, request.map_json)
        else:
            reply.reason = "Map revision changed"
        return reply

    def acknowledge(self, request, reply):
        """Model hardware acknowledgement against the current board session."""
        session_id, online = self.hardware_link
        reply.accepted = request.session_id == session_id and online and not self.emergency_active
        if reply.accepted:
            self.emergency_latched = False
        return reply

    def coverage(self, goal):
        """Generate a deterministic path with known samples for progress checks."""
        request = goal.request
        assert request.area_id == "lawn" and request.map_revision == "fixture-map-v1" and not request.preview_only
        segment = CoverageSegment(id="path-0", kind=CoverageSegment.CUT, direction=CoverageSegment.FORWARD)
        segment.path.header.frame_id = "map"
        segment.path.poses = [self.pose(x) for x in self.samples]
        segment.sample_ids = [f"sample-{i}" for i in range(len(self.samples))]
        goal.succeed()
        return PlanCoverage.Result(success=True, plan_id="plan:fixture", provider="fixture", provider_version="1",
                                   segments=[segment])

    def navigate(self, goal):
        """Drive the fixture toward the requested navigation target."""
        return self.drive(goal, [goal.request.pose.pose.position.x], NavigateToPose)

    def follow(self, goal):
        """Execute the requested sample sequence and track cutting and cancellation behavior."""
        if goal.request.controller_id == "fixture_unrelated":
            self.release_unrelated.wait(timeout=30)
            if goal.is_cancel_requested:
                goal.canceled()
            else:
                goal.succeed()
            return FollowPath.Result()
        samples = [pose.pose.position.x for pose in goal.request.path.poses]
        if self.hold_undock_velocity and goal.request.controller_id == "DockPath":
            self.undock_velocity_held.set()
            if not self.release_undock_velocity.wait(timeout=10):
                goal.abort()
                return FollowPath.Result(error_msg="Fixture did not release undock velocity")
        if goal.request.goal_checker_id == "cut_goal_checker":
            self.cut_starts.append(samples[0])
        return self.drive(goal, samples, FollowPath)

    def tracking_pose(self):
        """Return the controller observation used to confirm progress."""
        return self.pose(self.x)

    def drive(self, goal, samples, action):
        """Follow successive positions while checking cancellation and a wall-clock deadline."""
        end = time.monotonic() + 10.0
        target = samples[-1]
        while time.monotonic() < end:
            if goal.is_cancel_requested:
                # The command receiver must stop before the action acknowledges
                # cancellation, even when the previous source keeps publishing.
                for _ in range(10):
                    self.velocity(0.4)
                    time.sleep(0.025)
                while not self.allow_cancel_completion.wait(timeout=0.025):
                    self.velocity(0.4)
                goal.canceled()
                return action.Result()
            distance = target - self.x
            if action is FollowPath and (pose := self.tracking_pose()) is not None:
                feedback = FollowPath.Feedback()
                tracking = feedback.tracking_feedback
                tracking.robot_pose = pose
                tracking.header = tracking.robot_pose.header
                if samples[0] < target:
                    x = pose.pose.position.x
                    tracking.current_path_index = max(
                        (i for i in range(len(samples) - 1) if x >= samples[i]), default=0)
                goal.publish_feedback(feedback)
            if abs(distance) < 0.016:
                self.velocity(0.0)
                time.sleep(0.05)
                goal.succeed()
                return action.Result()
            self.velocity(max(-0.4, min(0.4, distance * 10)))
            time.sleep(0.025)
        goal.abort()
        return action.Result(error_msg="fixture drive timed out")

    def velocity(self, speed, manual=False):
        """Publish a stamped speed on the selected manual or navigation topic."""
        cmd = TwistStamped()
        cmd.header.frame_id = "base_link"
        cmd.header.stamp = self.message_stamp()
        cmd.twist.linear.x = speed
        (self.manual_pub if manual else self.velocity_pub).publish(cmd)

    def send(self, command, request_id, argument=""):
        """Submit one identified mission command and wait for its response."""
        request = MissionCommand.Request(command=command, request_id=request_id, argument=argument)
        future = self.command_client.call_async(request)
        until(future.done, command)
        return future.result()

    def start_manual_mowing(self, request_id):
        """Wait for manual mowing authorization and return the accepted response."""
        # The deadman and sensor data are rechecked when the command is processed.
        # A previous allowed snapshot can race an ordinary freshness timeout.
        attempt = 0

        def request_when_ready():
            """Retry with a fresh identifier when manual mowing becomes available."""
            nonlocal attempt
            if "StartManualMowing" not in self.state.allowed_commands:
                return None
            attempt += 1
            reply = self.send("StartManualMowing", f"{request_id}-{attempt}")
            if reply.accepted:
                return reply
            assert reply.reason_code in ("MANUAL_INPUT_REQUIRED", "HARDWARE_STATUS_STALE",
                                         "LOCALIZATION_NOT_READY", "BLADE_CONFIRMATION_UNAVAILABLE"), reply
            time.sleep(0.05)
            return None

        return until(request_when_ready, "manual mowing confirmed by fresh interlocks", timeout=5)

    def await_state(self, predicate, description, timeout=15):
        """Wait for a matching mission snapshot and report state details on timeout."""
        try:
            return until(lambda: predicate(state := self.state) and state, description, timeout)
        except AssertionError as error:
            recent = [(event.revision, event.state, event.substate, event.reason_code, event.request_id, event.detail)
                      for event in self.events[-10:]]
            raise AssertionError(f"{error}. Recent events {recent}; current {self.state}") from error


def stop(process):
    """Terminate the mission process and bound the wait for exit."""
    if process.poll() is not None:
        raise AssertionError(f"mission exited unexpectedly with status {process.returncode}")
    process.terminate()
    process.wait(timeout=6)


@contextmanager
def operator_doctor(fixture, directory):
    """Expose live operator diagnostics against the fixture's private configuration."""
    config = directory / "mower_params.yaml"
    config.write_text("schema_version: 3\nhardware: {profile: simulation}\n")
    (directory / "map.json").write_text(fixture.get_map(None, GetMap.Response()).map_json)
    package = Path(get_package_prefix("openmower_diagnostics"))
    executable = package / "lib/openmower_diagnostics/diagnostics_node"
    doctor = [package / "bin/openmower", "--config", config, "--data-dir", directory, "doctor", "--json"]
    observer = subprocess.Popen([executable, "--ros-args", "-p", f"config_path:={config}",
                                 "-p", f"data_dir:={directory}"])

    def read_state(state, nav_ready, observation=None):
        """Return diagnostic status only when it matches the expected mission observation."""
        status = json.loads(subprocess.check_output(doctor, timeout=5))
        mission = status["observations"].get("mission", {})
        if (status["state"] == state and status["mainboard_ready"] and mission.get("navigation_ready") is nav_ready
                and (observation is None or mission.get("navigation_observation") == observation)):
            return status
        return None

    try:
        yield read_state
    finally:
        if observer.poll() is None:
            observer.send_signal(signal.SIGINT)
            observer.wait(timeout=6)


def check_dock_diagnostics(fixture, directory):
    """Compare the docked mission snapshot with the operator's readiness report."""
    with operator_doctor(fixture, directory) as read_state:
        blocked = until(lambda: read_state("Docked", False, "inactive_reply"),
                        "doctor reporting an inactive navigation reply while docked", timeout=6)
        assert not blocked["ready_to_start"] and blocked["first_failure"] == "NAVIGATION_NOT_READY", blocked
        fault = blocked["faults"][0]
        assert "lifecycle manager" in fault["check"] and "active" in fault["recovery"], fault
        assert fault["observed"]["navigation_observation"] == "inactive_reply", fault
        fixture.navigation_active = True
        fixture.await_state(lambda value: value.state == "Docked" and "StartMowing" in value.allowed_commands,
                            "acknowledged, inhibited, ready")
        recovered = until(lambda: read_state("Docked", True), "doctor confirming navigation recovery", timeout=6)
        assert recovered["ready_to_start"] and recovered["first_failure"] is None, recovered


def check_paused_diagnostics(fixture, directory):
    """Check the operator diagnosis for a paused job."""
    with operator_doctor(fixture, directory) as read_state:
        assert fixture.send("StartNavigationTest", "navigation-interruption-test").accepted
        fixture.await_state(lambda value: value.state == "NavigationTest" and fixture.output.enable_drive,
                            "live follow action before navigation loss")
        fixture.navigation_active = False
        fixture.await_state(
            lambda state: (state.state == "Paused" and state.reason_code == "NAVIGATION_NOT_READY"
                           and "StartMowing=NAVIGATION_NOT_READY" in state.command_rejections),
            "paused by the inactive navigation guard",
        )
        blocked = until(lambda: read_state("Paused", False, "inactive_reply"),
                        "doctor reporting an inactive navigation reply while paused", timeout=6)
        assert blocked["first_failure"] == "NAVIGATION_NOT_READY", blocked
        assert blocked["faults"][0]["observed"]["navigation_observation"] == "inactive_reply", blocked
        receipt = fixture.send("StartMowing", "paused-nav-inactive")
        assert not receipt.accepted and receipt.reason_code == "NAVIGATION_NOT_READY", receipt

        fixture.navigation_active = True
        fixture.await_state(
            lambda state: (state.state == "Paused" and state.reason_code == "NAVIGATION_NOT_READY"
                           and "StartMowing=BLADE_CONFIRMATION_UNAVAILABLE" in state.command_rejections),
            "navigation recovered with cutting still blocked",
        )
        recovered = until(lambda: read_state("Paused", True), "doctor reporting the remaining blocker", timeout=6)
        assert recovered["first_failure"] == "BLADE_CONFIRMATION_UNAVAILABLE", recovered
        assert not recovered["ready_to_start"]
        assert fixture.send("StartMowing", "paused-nav-inactive") == receipt
        current = fixture.send("StartMowing", "paused-blade-unavailable")
        assert not current.accepted and current.reason_code == "BLADE_CONFIRMATION_UNAVAILABLE", current


def navigation_readiness_scenario(fixture, executable, chart, directory):
    """Distinguish missing, inactive and stale lifecycle responses during startup."""
    service_name = "/test_navigation/lifecycle/is_active"
    allow_reply = threading.Event()
    received_request = threading.Event()
    last_active_reply = 0.0

    def reply(_, response):
        """Return the controlled lifecycle response and track the last active reply."""
        nonlocal last_active_reply
        received_request.set()
        if allow_reply.wait(timeout=8) and fixture.navigation_active:
            last_active_reply = time.monotonic()
            response.success = True
        return response

    def await_detail(phrase):
        """Wait for the expected navigation readiness explanation in mission state."""
        return fixture.await_state(lambda value: value.state == "Docked" and not value.navigation_ready
                                   and phrase in value.detail and f"({service_name})" in value.detail,
                                   phrase, timeout=5)

    fixture.emergency_active = fixture.emergency_latched = False
    process = subprocess.Popen([executable, "--ros-args", "-p", f"checkpoint_path:={directory / 'checkpoint'}",
                                "-p", f"chart_path:={chart}", "-p", "publish_yasmin_viewer:=false",
                                "-p", f"nav2_readiness_service:={service_name}", "-p", "enable_mower:=true"])
    try:
        initial = fixture.await_state(lambda value: value.state in ("Docked", "Emergency"),
                                      "docked startup or hardware rediscovery")
        if initial.state == "Emergency":
            assert initial.reason_code == "HARDWARE_STATUS_UNKNOWN" and not initial.job_id, initial
            fixture.await_state(lambda value: "AcknowledgeEmergency" in value.allowed_commands,
                                "a clear hardware cause after startup rediscovery")
            assert fixture.send("AcknowledgeEmergency", "readiness-startup-discovery-ack").accepted
        await_detail("Waiting to discover")
        fixture.create_service(Trigger, service_name, reply, callback_group=ReentrantCallbackGroup())
        until(received_request.is_set, "the first readiness request")
        await_detail("Waiting for the first")
        await_detail("request timed out")
        allow_reply.set()
        await_detail("reported inactive")
        fixture.navigation_active = True
        fixture.await_state(lambda value: value.navigation_ready and "StartMowing" in value.allowed_commands,
                            "a fresh active reply enables StartMowing", timeout=5)
        allow_reply.clear()
        until(lambda: time.monotonic() - last_active_reply >= 1.5, "positive reply approaching expiry")
        assert fixture.state.navigation_ready, fixture.state
        await_detail("request timed out")
        assert time.monotonic() - last_active_reply >= 1.9
        denied = fixture.send("StartMowing", "no-fresh-navigation-reply")
        assert not denied.accepted and denied.reason_code == "NAVIGATION_NOT_READY", denied
        allow_reply.set()
        fixture.await_state(lambda value: value.state == "Docked" and value.navigation_ready
                            and "StartMowing" in value.allowed_commands, "recovery after a stopped readiness service")
        assert fixture.enabled_drive_count == fixture.enabled_blade_count == 0
    finally:
        allow_reply.set()
        stop(process)


def scenario(fixture, executable, chart, directory):
    """Check mission commands, cut progress, stops and recovery across a restart."""
    checkpoint = str(directory / "job.checkpoint")
    command = [executable, "--ros-args", "-p", f"checkpoint_path:={checkpoint}", "-p", f"chart_path:={chart}",
               "-p", "publish_yasmin_viewer:=false", "-p", "dock_settle_seconds:=0.20", "-p", "enable_mower:=true",
               "-p", "mow_angle_increment_degrees:=15.0"]
    process = subprocess.Popen(command)
    try:
        until(fixture.command_client.service_is_ready, "mission services")
        fixture.await_state(lambda value: value.state == "Emergency", "startup emergency")
        assert not fixture.send("AcknowledgeEmergency", "active-cause").accepted
        fixture.emergency_active = False
        fixture.await_state(lambda value: "AcknowledgeEmergency" in value.allowed_commands, "cause clear")
        assert fixture.send("AcknowledgeEmergency", "acknowledgement").accepted
        fixture.await_state(lambda value: value.state == "Docked", "acknowledged, inhibited")
        blocked = fixture.send("StartMowing", "nav2-inactive")
        assert not blocked.accepted and blocked.reason_code == "NAVIGATION_NOT_READY", blocked
        check_dock_diagnostics(fixture, directory)
        for _ in range(10):
            fixture.velocity(0.4)
            time.sleep(0.02)
        assert fixture.enabled_drive_count == fixture.enabled_blade_count == 0

        fixture.dock_heading_available = False
        fixture.await_state(lambda value: "StartMowing=LOCALIZATION_NOT_READY" in value.command_rejections,
                            "known dock pose without a usable departure heading")
        # A late valid status from before the interruption must not qualify this request.
        delayed = LocalizationStatus(position_valid=True, heading_valid=True, odometry_valid=True, dock_pose_valid=True)
        delayed.header.stamp = (fixture.get_clock().now() - Duration(seconds=1.1)).to_msg()
        fixture.localization_pub.publish(delayed)
        stale = fixture.send("StartMowing", "dock-heading-stale")
        assert not stale.accepted and stale.reason_code == "LOCALIZATION_NOT_READY", stale
        fixture.dock_heading_available = True
        fixture.await_state(lambda value: "StartMowing" in value.allowed_commands, "fresh dock heading")
        assert fixture.send("StartMowing", "dock-heading-stale") == stale
        assert fixture.state.state == "Docked" and fixture.enabled_drive_count == fixture.enabled_blade_count == 0

        fixture.publish_pose = False
        fixture.await_state(lambda value: "StartMowing=LOCALIZATION_NOT_READY" in value.command_rejections,
                            "departure heading present but dock pose stale")
        stale_pose = fixture.send("StartMowing", "dock-pose-stale")
        assert not stale_pose.accepted and stale_pose.reason_code == "LOCALIZATION_NOT_READY", stale_pose
        fixture.publish_pose = True
        fixture.await_state(lambda value: "StartMowing" in value.allowed_commands, "fresh dock pose")
        assert fixture.enabled_drive_count == fixture.enabled_blade_count == 0

        fixture.gated_dock_heading_available = False
        request = fixture.send("StartMowing", "initial-start")
        assert request.accepted, request
        fixture.await_state(lambda value: value.state == "Paused" and value.reason_code == "LOCALIZATION_NOT_READY",
                            "departure inhibited after the GNSS handoff lost heading")
        assert fixture.x == fixture.dock and fixture.enabled_drive_count == fixture.enabled_blade_count == 0
        fixture.gated_dock_heading_available = True
        fixture.await_state(lambda value: "Resume" in value.allowed_commands, "heading and explicit Resume available")
        assert fixture.state.state == "Paused" and fixture.enabled_drive_count == fixture.enabled_blade_count == 0

        fixture.block_follow_controller = "DockPath"
        fixture.block_follow = True
        try:
            assert fixture.send("Resume", "resume-with-undock-offer").accepted
            until(fixture.follow_request_arrived.is_set, "offered undock goal waiting on acceptance")
            fixture.gated_dock_heading_available = False
            fixture.await_state(lambda value: value.state == "Paused" and value.substate == "Cancelling"
                                and value.reason_code == "LOCALIZATION_NOT_READY",
                                "departure heading lost while awaiting undock action acceptance")
            assert fixture.enabled_drive_count == fixture.enabled_blade_count == 0
            assert fixture.send("Resume", "resume-undock-before-cancel").reason_code == "PREVIOUS_GOAL_NOT_IDLE"
            fixture.gated_dock_heading_available = True
        finally:
            fixture.allow_follow.set()
            fixture.block_follow_controller = "FollowPath"
            fixture.block_follow = False
        fixture.await_state(lambda value: "Resume" in value.allowed_commands, "late undock action cancelled")
        assert fixture.cancelled_uuids
        assert fixture.x == fixture.dock and fixture.enabled_drive_count == fixture.enabled_blade_count == 0
        fixture.allow_follow.clear()
        fixture.follow_request_arrived.clear()
        fixture.hold_undock_velocity = True
        try:
            assert fixture.send("Resume", "resume-fresh-dock-heading").accepted
            until(fixture.undock_velocity_held.is_set, "accepted undock goal without motion")
            fixture.stop_dock_charging = True
            until(fixture.charging_lost_before_motion.is_set, "charging open while contact and standstill persist")
            assert fixture.x == fixture.dock and fixture.enabled_drive_count == fixture.enabled_blade_count == 0
        finally:
            fixture.release_undock_velocity.set()
            fixture.hold_undock_velocity = False
        fixture.await_state(lambda value: value.state == "Cutting" and value.confirmed_index >= 1,
                            "first contiguous cut")
        fixture.stop_dock_charging = False
        assert not fixture.send("DeleteMaps", "clear-while-cutting").accepted
        assert fixture.saved_map is None
        fixture.allow_cancel_completion.clear()
        try:
            assert fixture.send("Pause", "pause").accepted
            fixture.await_state(lambda value: value.state == "Paused" and value.substate == "Cancelling",
                                "paused while the controller still owns the previous goal")
            until(lambda: not fixture.output.enable_drive and not fixture.output.enable_blade, "inhibited permits")
            between = fixture.send("Resume", "resume-while-cancelling")
            assert not between.accepted and between.reason_code == "PREVIOUS_GOAL_NOT_IDLE", between
        finally:
            fixture.allow_cancel_completion.set()
        original = fixture.await_state(lambda value: value.state == "Paused" and "Resume" in value.allowed_commands,
                                       "terminal cancellation")
        assert original.confirmed_index == 1
        stop(process)
        process = subprocess.Popen(command)
        restored = fixture.await_state(
            lambda value: value.session_id != original.session_id and
            (value.state == "Emergency" or (value.state == "Paused" and "Resume" in value.allowed_commands)),
            "restored paused job or explicit stop")
        if restored.state == "Emergency":
            assert restored.reason_code == "HARDWARE_STATUS_UNKNOWN"
            fixture.await_state(lambda value: "AcknowledgeEmergency" in value.allowed_commands, "fresh restart status")
            assert fixture.send("AcknowledgeEmergency", "acknowledge-first-restart").accepted
            restored = fixture.await_state(lambda value: value.state == "Paused" and "Resume" in value.allowed_commands,
                                           "acknowledged, still paused")
        assert restored.job_id == original.job_id and restored.confirmed_index == original.confirmed_index

        replay = fixture.send("StartMowing", "initial-start")
        assert replay.accepted and replay.revision == request.revision
        assert fixture.state.state == "Paused", "Replayed command restarted motion."
        assert fixture.send("Resume", "resume").accepted
        fixture.await_state(lambda value: value.state == "Docked" and value.reason_code == "DOCK_CHARGING_CONFIRMED",
                            "verified cut, return and charging")
        assert fixture.cut_starts == [-0.25, 0.0], fixture.cut_starts
        completion = until(lambda: next((event for event in fixture.events
                                         if event.reason_code == "JOB_VERIFIED_COMPLETE"), None),
                           "completed-job event")
        assert completion.job_id == original.job_id
        assert not fixture.state.job_id
        assert math.isclose(fixture.state.angle_offset_radians, math.pi / 12)

        fixture.feedback_available = False
        fixture.await_state(lambda value: "StartMowing" not in value.allowed_commands, "blade unavailable")
        check_paused_diagnostics(fixture, directory)
        blades = fixture.enabled_blade_count
        assert fixture.send("StartNavigationTest", "blade-off-test").accepted
        result = fixture.await_state(lambda value: value.reason_code == "BLADE_OFF_TEST_FINISHED", "blade-off test")
        assert not result.job_id and not result.confirmed_index
        assert fixture.enabled_blade_count == blades

        assert fixture.send("StartNavigationTest", "dock-preempted-test").accepted
        fixture.await_state(lambda value: value.state == "NavigationTest" and fixture.output.enable_drive,
                            "live follow action before preemption")
        assert fixture.send("Dock", "dock-active-test").accepted
        until(lambda: not fixture.output.enable_drive and not fixture.output.enable_blade,
              "preemption inhibited permits")
        fixture.await_state(lambda value: value.state == "Docked" and value.reason_code == "DOCK_CHARGING_CONFIRMED",
                            "dock after terminal cancellation")
        assert any(event.reason_code == "DOCK_REQUESTED" for event in fixture.events)

        foreign = fixture.follow_client.send_goal_async(FollowPath.Goal(controller_id="fixture_unrelated"))
        until(foreign.done, "unrelated follow goal accepted")
        unrelated = foreign.result()
        assert unrelated.accepted
        unrelated_uuid = bytes(unrelated.goal_id.uuid).hex()
        unrelated_result = unrelated.get_result_async()

        fixture.block_follow = True
        assert fixture.send("StartNavigationTest", "interrupted-blade-off-test").accepted
        assert fixture.follow_request_arrived.wait(timeout=15), "follow goal never reached the action server"
        pending = re.search(r'"follow_path:([0-9a-f]{32})"', Path(checkpoint).read_text())
        assert pending, "follow goal reached the server before its UUID was committed"
        lost_uuid = pending.group(1)
        previous_session = fixture.state.session_id
        until(lambda: not fixture.output.enable_drive, "inhibited during pending goal acceptance")
        drive_count = fixture.enabled_drive_count
        journal_before_recovery = Path(checkpoint).read_bytes()
        process.kill()
        process.wait(timeout=6)
        fixture.publish_hardware = False
        process = subprocess.Popen(command)
        fixture.await_state(lambda value: value.session_id != previous_session, "restarted mission")
        until(lambda: (lost_uuid, CancelGoal.Response.ERROR_UNKNOWN_GOAL_ID) in fixture.cancel_responses,
              "unknown UUID after targeted cancellation while acceptance was deferred")
        fixture.await_state(lambda value: value.state == "Emergency"
                            and value.reason_code == "HARDWARE_STATUS_UNKNOWN", "hardware loss stays latched")
        journal = f"follow_path:{lost_uuid}"
        unknown = (lost_uuid, CancelGoal.Response.ERROR_UNKNOWN_GOAL_ID)
        until(lambda: fixture.cancel_responses.count(unknown) >= 2 or journal not in Path(checkpoint).read_text(),
              "targeted cancellation retried while acceptance was deferred", timeout=6)
        assert fixture.state.substate == "PreviousActionPending" and journal in Path(checkpoint).read_text(), (
            "the unknown result released ownership before the older request was accepted")
        reset_action = executable.with_name("reset_action")
        locked = subprocess.run([reset_action, "--confirm-server-stopped", checkpoint, journal],
                                capture_output=True, text=True, timeout=3)
        assert locked.returncode != 0 and "exclusive mission checkpoint lock" in locked.stderr
        assert not fixture.send("StartNavigationTest", "start-with-pending-action").accepted
        assert fixture.enabled_drive_count == drive_count and fixture.enabled_blade_count == blades
        fixture.allow_follow.set()
        until(lambda: fixture.goal_states.get(lost_uuid) == GoalStatus.STATUS_CANCELED,
              "the formerly unknown UUID reached terminal cancellation")
        fixture.await_state(lambda value: value.state == "Emergency"
                            and value.reason_code == "HARDWARE_STATUS_UNKNOWN"
                            and value.substate != "PreviousActionPending", "action recovery preserved the stop reason")
        assert journal not in Path(checkpoint).read_text()
        assert lost_uuid in fixture.cancelled_uuids
        assert unrelated_uuid not in fixture.cancelled_uuids and not unrelated_result.done()
        fixture.release_unrelated.set()
        assert fixture.enabled_drive_count == drive_count and fixture.enabled_blade_count == blades

        fixture.publish_hardware = True
        fixture.await_state(lambda value: "AcknowledgeEmergency" in value.allowed_commands, "fresh restart hardware")
        assert fixture.send("AcknowledgeEmergency", "acknowledge-restart").accepted
        fixture.await_state(lambda value: value.state == "Ready", "restart acknowledged without motion")
        for _ in range(10):
            fixture.velocity(0.4)
            time.sleep(0.02)
        assert fixture.enabled_drive_count == drive_count and fixture.enabled_blade_count == blades

        # A separate stopped test checkpoint exercises the exact-match reset.
        offline = directory / "offline-checkpoint"
        offline.write_bytes(journal_before_recovery)
        rejected = subprocess.run([reset_action, "--confirm-server-stopped", offline, "follow_path:wrong"],
                                  capture_output=True, text=True, timeout=3)
        assert rejected.returncode != 0 and offline.read_bytes() == journal_before_recovery
        subprocess.run([reset_action, "--confirm-server-stopped", offline, journal], check=True, timeout=3)
        assert offline.read_bytes() == journal_before_recovery.replace(journal.encode(), b"", 1)

        fixture.feedback_available = True
        fixture.await_state(lambda value: "StartRecording" in value.allowed_commands, "current map ready for recording")
        recording_reply = fixture.send("StartRecording", "record")
        assert recording_reply.accepted, recording_reply
        recording = fixture.await_state(lambda value: value.state == "Recording", "recording snapshot")
        assert math.isclose(recording.angle_offset_radians, math.pi / 12)
        assert not fixture.send("StartManualMowing", "no-input").accepted
        fixture.manual_request = 0.0
        time.sleep(0.10)
        fixture.manual_request = 0.15
        fixture.start_manual_mowing("manual-start")
        fixture.await_state(lambda value: value.substate == "ManualMowing" and fixture.output.enable_blade,
                            "manual blade confirmed")
        fixture.manual_request = 0.0
        fixture.await_state(lambda value: value.reason_code == "MANUAL_INPUT_RELEASED"
                            and not fixture.output.enable_blade, "neutral disables manual blade")
        blades = fixture.enabled_blade_count
        fixture.manual_request = 0.15
        time.sleep(0.25)
        assert not fixture.output.enable_blade and fixture.enabled_blade_count == blades
        fixture.start_manual_mowing("manual-restart")
        until(lambda: fixture.output.enable_blade, "separately restarted blade")
        assert fixture.send("StopManualMowing", "manual-stop").accepted
        until(lambda: not fixture.output.enable_blade, "explicit blade stop")
        fixture.manual_request = 0.0
        assert fixture.send("DiscardRecording", "discard-recording").accepted
        fixture.await_state(lambda value: "DeleteMaps" in value.allowed_commands, "idle map controls")
        assert fixture.send("DeleteMaps", "clear-idle-map").accepted
        until(lambda: any(event.reason_code == "MAP_CLEARED" for event in fixture.events),
              "confirmed map service commit")
        revision, body = fixture.saved_map
        document = json.loads(body)
        assert revision == "fixture-map-v2" and document["areas"] == [] and document["docking_stations"] == []
    finally:
        fixture.allow_follow.set()
        fixture.release_unrelated.set()
        fixture.publish_hardware = True
        if process.poll() is None:
            stop(process)


def main():
    """Run the ROS mission scenarios with separate checkpoints and fixture cleanup."""
    parser = argparse.ArgumentParser()
    parser.add_argument("executable", type=Path)
    parser.add_argument("chart", type=Path)
    parser.add_argument("--navigation-readiness-only", action="store_true")
    args = parser.parse_args()
    rclpy.init()
    fixture = Fixture()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(fixture)
    worker = threading.Thread(target=executor.spin)
    firmware = threading.Thread(target=fixture.run_plant)
    worker.start()
    firmware.start()
    try:
        with tempfile.TemporaryDirectory() as directory:
            test = navigation_readiness_scenario if args.navigation_readiness_only else scenario
            test(fixture, args.executable, args.chart, Path(directory))
    finally:
        fixture.finish_plant.set()
        firmware.join(timeout=3)
        executor.shutdown()
        worker.join(timeout=5)
        fixture.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
