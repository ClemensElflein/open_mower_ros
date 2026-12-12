"""Reconcile a finished action when its original result response is missing."""

from pathlib import Path
import shlex
import sys
import tempfile
import threading
import time

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from nav2_msgs.action import FollowPath
import rclpy
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile
from rclpy.service_introspection import ServiceIntrospectionState
from rclpy.time import Time

from mission_parity_test import mission
from mission_ros_test import Fixture, until


class ResultFaultServer(ActionServer):
    """Separate action completion from delivery of the result to the client."""

    def __init__(self, fixture, reply_to_retry):
        """Intercept action result requests and optionally answer a retry."""
        self.reply_to_retry = reply_to_retry
        self.fault_cut = fixture.fault_cut
        self.requests = []
        self.original_request = None
        self.original_id = None
        super().__init__(fixture, FollowPath, "follow_path", fixture.follow, callback_group=ReentrantCallbackGroup(),
                         cancel_callback=fixture.cancel_goal)
        self.configure_introspection(fixture.get_clock(), QoSProfile(depth=30),
                                     ServiceIntrospectionState.CONTENTS)

    async def _execute_get_result_request(self, request_header_and_message):
        """Hold the first result request and distinguish retries by goal UUID."""
        _, request = request_header_and_message
        identity = bytes(request.goal_id.uuid).hex()
        self.requests.append(identity)
        if self.original_request is None:
            goal = self._goal_handles.get(bytes(request.goal_id.uuid))
            if not self.fault_cut or (goal and goal.request.goal_checker_id == "cut_goal_checker"):
                # Suppress the original request but leave the real terminal status
                # and the result cache available for a second exact-UUID read.
                self.original_request = request_header_and_message
                self.original_id = identity
                return
        if identity != self.original_id or self.reply_to_retry:
            await super()._execute_get_result_request(request_header_and_message)

    async def send_delayed_original(self):
        """Release the original response after the retry path has run."""
        await super()._execute_get_result_request(self.original_request)


class ResultFixture(Fixture):
    """Control the order of undock completion, cancellation and result delivery."""

    def __init__(self, reply_to_retry, fault_cut=False):
        """Replace the path server with one that can delay or corrupt a result."""
        super().__init__()
        self.fault_cut = fault_cut
        self.cut_id = None
        self.emergency_active = self.emergency_latched = False
        self.navigation_active = True
        self.observed_hardware = None
        self.undock_id = None
        self.hold_cancel_undock = False
        self.first_undock_done = threading.Event()
        self.servers[1].destroy()
        self.servers[1] = self.result_server = ResultFaultServer(self, reply_to_retry)

    def blade_evidence(self, hardware, output, active):
        """Retain the last hardware observation available to the mission."""
        super().blade_evidence(hardware, output, active)
        if self.publish_hardware:
            self.observed_hardware = hardware

    def stopped_after_discovery(self, stop):
        """Require fresh, matching session data and disabled outputs after discovery."""
        hardware = self.observed_hardware
        output, received = self._permit
        if hardware is None or output.session_id != hardware.session_id or not hardware.session_id:
            return False
        now = self.get_clock().now().nanoseconds
        stopped_at = Time.from_msg(stop.header.stamp).nanoseconds
        for sample in hardware, output:
            stamp = Time.from_msg(sample.header.stamp).nanoseconds
            if stamp <= stopped_at or not 0 <= now - stamp < 200_000_000:
                return False
        return (time.monotonic() - received < 0.2 and hardware.online and hardware.emergency_known
                and not hardware.emergency_active and not hardware.emergency_latched
                and hardware.dock_contact and hardware.charging and hardware.blade_feedback_valid
                and abs(hardware.blade_rpm) < 1 and not output.enable_drive and not output.enable_blade
                and self.enabled_drive_count == self.enabled_blade_count == 0)

    def follow(self, goal):
        """Simulate delayed undock cancellation or a controller error after a cut."""
        first_undock = self.undock_id is None and goal.request.controller_id == "DockPath"
        if first_undock:
            self.undock_id = bytes(goal.goal_id.uuid).hex()
            if self.hold_cancel_undock:
                # Keep the real action handle active until the test releases it.
                # The previous controller keeps issuing velocity during cancellation.
                while not self.finish_plant.wait(0.025):
                    if goal.is_cancel_requested and self.allow_cancel_completion.is_set():
                        goal.canceled()
                        return FollowPath.Result()
                    self.velocity(-0.4)
                goal.abort()
                return FollowPath.Result()
        outcome = super().follow(goal)
        if first_undock and goal.status == GoalStatus.STATUS_SUCCEEDED:
            self.first_undock_done.set()
        if self.fault_cut and goal.request.goal_checker_id == "cut_goal_checker":
            assert goal.status == GoalStatus.STATUS_SUCCEEDED
            self.cut_id = bytes(goal.goal_id.uuid).hex()
            outcome.error_code = FollowPath.Result.INVALID_PATH
            outcome.error_msg = "Injected controller result error"
        return outcome


def saved_checkpoint(checkpoint):
    """Decode the quoted fields of the stored job record."""
    return shlex.split(checkpoint.read_text().splitlines()[1])


def start_undock(fixture, checkpoint, *, force_discovery_stop=False):
    """Capture the first undock goal and its durable job identity."""
    if force_discovery_stop:
        # Hold the feed through the real startup interlock before the cut-error case.
        stop = fixture.await_state(lambda value: value.state == "Emergency", "cold hardware discovery stop")
        assert stop.reason_code == "HARDWARE_STATUS_UNKNOWN" and fixture.observed_hardware is None, stop
        assert fixture.enabled_drive_count == fixture.enabled_blade_count == 0
        fixture.publish_hardware = True

    def docked(value):
        """Require both docked state and permission to start a new mowing job."""
        return (value.state == "Docked" and "StartMowing" in value.allowed_commands
                and fixture.command_client.service_is_ready())

    initial = fixture.await_state(lambda value: value.state == "Emergency" or docked(value),
                                  "docked start readiness or hardware discovery stop")
    if initial.state == "Emergency":
        assert initial.reason_code == "HARDWARE_STATUS_UNKNOWN" and not initial.job_id, initial
        fixture.await_state(lambda value: value.state == "Emergency" and value.session_id == initial.session_id
                            and value.reason_code == "HARDWARE_STATUS_UNKNOWN"
                            and "AcknowledgeEmergency" in value.allowed_commands
                            and fixture.command_client.service_is_ready() and fixture.stopped_after_discovery(initial),
                            "fresh matched hardware and inhibited actuators after startup discovery")
        assert fixture.send("AcknowledgeEmergency", "startup-discovery-ack").accepted
        fixture.await_state(lambda value: value.session_id == initial.session_id and docked(value),
                            "docked after explicit startup acknowledgement")
        assert fixture.enabled_drive_count == fixture.enabled_blade_count == 0

    receipt = fixture.send("StartMowing", "undock")
    assert receipt.accepted, receipt
    fixture.await_state(lambda value: value.state == "Undocking", "active undock")
    uuid = until(lambda: fixture.undock_id, "exact undock UUID")
    fields = saved_checkpoint(checkpoint)
    assert fields[9] == f"follow_path:{uuid}"
    return uuid, fields[0]


def scenario(fixture, executor, executable, graph, checkpoint, reply_to_retry):
    """Check resolution of a missing result and handling of a late duplicate."""
    with mission(executable, graph, checkpoint, "mode:=auto"):
        uuid, job = start_undock(fixture, checkpoint)
        until(fixture.first_undock_done.is_set, "terminal action status published")

        if reply_to_retry:
            until(lambda: any(event.reason_code == "UNDOCKED" for event in fixture.events),
                  "verified undock through recovered result payload", timeout=5)
        else:
            paused = fixture.await_state(
                lambda value: value.state == "Paused" and value.reason_code == "ACTION_RESULT_UNAVAILABLE"
                and "Resume" in value.allowed_commands, "paused with the exact terminal goal settled", timeout=5,
            )
            assert paused.job_id == job and paused.confirmed_index == 0
            assert not saved_checkpoint(checkpoint)[9]
            assert not fixture.output.enable_drive and not fixture.output.enable_blade
            assert not any(event.reason_code == "UNDOCKED" for event in fixture.events)

        assert fixture.result_server.requests.count(uuid) == 2, fixture.result_server.requests
        delayed = executor.create_task(fixture.result_server.send_delayed_original)
        until(delayed.done, "late original response sent")
        delayed.result()
        time.sleep(0.25)
        assert fixture.result_server.requests.count(uuid) == 2

        if reply_to_retry:
            assert sum(event.reason_code == "UNDOCKED" for event in fixture.events) == 1
        else:
            assert fixture.state.state == "Paused" and not fixture.output.enable_drive and not fixture.output.enable_blade
            assert fixture.send("Resume", "explicit-resume").accepted
            resumed = fixture.await_state(lambda value: value.reason_code == "MOWING_AUTHORIZED", "explicit resumption")
            assert resumed.job_id == paused.job_id


def cut_error_scenario(fixture, executable, graph, checkpoint):
    """Require the mission to honor a controller error despite successful action status."""
    with mission(executable, graph, checkpoint):
        _, job = start_undock(fixture, checkpoint, force_discovery_stop=True)
        fixture.await_state(lambda value: value.state == "Cutting", "cut with live blade confirmation")
        failed = fixture.await_state(
            lambda value: value.state == "Paused" and value.reason_code == "NAVIGATION_FAILED"
            and "Resume" in value.allowed_commands, "recovered payload's nonzero controller error", timeout=12,
        )
        assert failed.job_id == job and failed.segment_index == 0
        assert failed.detail == "Injected controller result error"
        assert fixture.result_server.original_id == fixture.cut_id
        assert fixture.result_server.requests.count(fixture.cut_id) == 2
        assert not any(event.reason_code in ("SEGMENT_CUT", "JOB_VERIFIED_COMPLETE") for event in fixture.events)
        assert not fixture.output.enable_drive and not fixture.output.enable_blade


def emergency_scenario(fixture, executable, graph, checkpoint, terminal_before_trip):
    """Prevent a late action completion from overriding a hardware emergency."""
    fixture.hold_cancel_undock = not terminal_before_trip
    with mission(executable, graph, checkpoint):
        if not terminal_before_trip:
            fixture.allow_cancel_completion.clear()
        try:
            uuid, _ = start_undock(fixture, checkpoint)
            if terminal_before_trip:
                until(fixture.first_undock_done.is_set, "terminal action without its result")
                until(lambda: fixture.goal_states.get(uuid) == GoalStatus.STATUS_SUCCEEDED,
                      "published success for the undock UUID")
            else:
                until(lambda: fixture.goal_states.get(uuid) == GoalStatus.STATUS_EXECUTING
                      and fixture.output.enable_drive, "executing undock and permitted drive before emergency")
            until(lambda: fixture.result_server.original_id == uuid, "withheld result for the undock UUID")
            fixture.emergency_active = fixture.emergency_latched = True
            fixture.await_state(lambda value: value.state == "Emergency" and value.reason_code == "HARDWARE_EMERGENCY",
                                "physical emergency latched")
            until(lambda: not fixture.output.enable_drive and not fixture.output.enable_blade,
                  "inhibited output before cancellation finishes")
            permits = fixture.enabled_drive_count, fixture.enabled_blade_count
            if not terminal_before_trip:
                until(lambda: (uuid, CancelGoal.Response.ERROR_GOAL_TERMINATED) in fixture.cancel_responses,
                      "ambiguous repeated cancel for the held UUID", timeout=6)
                assert (uuid, CancelGoal.Response.ERROR_NONE) in fixture.cancel_responses
                observed_at = fixture.get_clock().now().nanoseconds
                fresh = fixture.await_state(
                    lambda value: Time.from_msg(value.header.stamp).nanoseconds > observed_at + 150_000_000,
                    "fresh mission state after the repeated cancel reply")
                assert fixture.goal_states.get(uuid) == GoalStatus.STATUS_CANCELING
                assert saved_checkpoint(checkpoint)[9] == f"follow_path:{uuid}", (
                    "the ambiguous reply released ownership of the still-canceling goal")
                assert fresh.state == "Emergency" and fresh.substate == "PreviousActionPending", fresh
                assert (fixture.enabled_drive_count, fixture.enabled_blade_count) == permits
                assert not fixture.send("Resume", "resume-while-canceling").accepted
                fixture.allow_cancel_completion.set()
                until(lambda: fixture.goal_states.get(uuid) == GoalStatus.STATUS_CANCELED,
                      "terminal status for the released UUID")
            until(lambda: not saved_checkpoint(checkpoint)[9], "exact terminal status clears goal journal", timeout=6)
            assert fixture.state.state == "Emergency" and fixture.state.reason_code == "HARDWARE_EMERGENCY"
            assert not fixture.output.enable_drive and not fixture.output.enable_blade
            assert (fixture.enabled_drive_count, fixture.enabled_blade_count) == permits
            assert not any(event.reason_code == "UNDOCKED" for event in fixture.events)
        finally:
            fixture.allow_cancel_completion.set()


def main():
    """Exercise result retries, missing responses and emergency races in separate runs."""
    executable, graph = map(Path, sys.argv[1:])
    rclpy.init()
    try:
        for case in ("retry", "missing", "cut_error", "terminal_emergency", "cancel_emergency"):
            fixture = ResultFixture(case in ("retry", "cut_error"), fault_cut=case == "cut_error")
            fixture.hardware_link = (f"action-result-{case}", True)
            fixture.publish_hardware = case != "cut_error"
            executor = MultiThreadedExecutor(num_threads=4)
            executor.add_node(fixture)
            worker = threading.Thread(target=executor.spin)
            firmware = threading.Thread(target=fixture.run_plant)
            worker.start()
            firmware.start()
            try:
                with tempfile.TemporaryDirectory() as temporary:
                    checkpoint = Path(temporary) / "checkpoint"
                    if case in ("retry", "missing"):
                        scenario(fixture, executor, executable, graph, checkpoint, case == "retry")
                    elif case == "cut_error":
                        cut_error_scenario(fixture, executable, graph, checkpoint)
                    else:
                        emergency_scenario(fixture, executable, graph, checkpoint, case == "terminal_emergency")
            finally:
                fixture.finish_plant.set()
                firmware.join(timeout=3)
                executor.shutdown()
                worker.join(timeout=5)
                for server in fixture.servers:
                    server.destroy()
                fixture.follow_client.destroy()
                fixture.destroy_node()
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
