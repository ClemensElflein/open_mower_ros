"""A delayed TF can resolve the original cutting observation or stop the cut."""

import os
from pathlib import Path
import shlex
import sys
import tempfile
import threading
import time

from geometry_msgs.msg import TransformStamped
from openmower_interfaces.msg import HardwareStatus
from openmower_interfaces.srv import MissionCommand
import rclpy
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from tf2_ros import TransformBroadcaster

from mission_parity_test import mission
from mission_ros_test import Fixture, until


class TrackingFixture(Fixture):
    """Control when a controller pose can be transformed into the map frame."""

    samples = [index * 0.1 for index in range(18)]

    def __init__(self):
        """Prepare a delayed transform stream and a signal for unresolved observations."""
        super().__init__()
        self.x = 0.0
        self.emergency_active = False
        self.emergency_latched = False
        self.navigation_active = True
        self.transforms = TransformBroadcaster(self)
        self.delay = Duration(seconds=0.15)
        self.mode = "delayed"
        self.unresolved_seen = threading.Event()

    def plant(self):
        """Broadcast the tracking frame behind the current plant time."""
        super().plant()
        transform = TransformStamped()
        transform.header.stamp = (self.get_clock().now() - self.delay).to_msg()
        transform.header.frame_id = "map"
        transform.child_frame_id = "tracking_odom"
        transform.transform.rotation.w = 1.0
        self.transforms.sendTransform(transform)

    def tracking_pose(self):
        """Select a known, delayed or unavailable frame for controller feedback."""
        pose = super().tracking_pose()
        if self.mode == "delayed":
            pose.header.frame_id = "tracking_odom"
        if self.mode == "missing":
            pose.header.frame_id = "unknown_controller_frame"
            self.unresolved_seen.set()
        return pose


class StorageFixture(TrackingFixture):
    """Compare cut goal admission with the ownership record on disk."""

    def __init__(self):
        """Track checkpoint ownership and the number of submitted cut goals."""
        super().__init__()
        self.mode = "map"
        self.checkpoint = None
        self.wrong_blade_request = False
        self.cut_requests = 0

    def blade_evidence(self, hardware, output, active):
        """Optionally detach the reported blade speed from its request ID."""
        super().blade_evidence(hardware, output, active)
        if self.wrong_blade_request and hardware.blade_request_state == HardwareStatus.BLADE_POWER_SENT:
            hardware.blade_request_id = 0

    def follow_goal(self, goal):
        """Count cutting requests at the point of goal admission."""
        if goal.goal_checker_id == "cut_goal_checker":
            self.cut_requests += 1
        return super().follow_goal(goal)

    def follow(self, goal):
        """Require the saved action UUID to match the accepted cutting goal."""
        if goal.request.goal_checker_id == "cut_goal_checker":
            identity = self.pending_action()
            assert identity == f"follow_path:{bytes(goal.goal_id.uuid).hex()}", identity
        return super().follow(goal)

    def pending_action(self):
        """Read the pending action identity from the durable checkpoint."""
        return shlex.split(self.checkpoint.read_text().splitlines()[1])[9]


def scenario(fixture):
    """Allow delayed transforms and pause before crediting an unresolvable pose."""
    fixture.await_state(lambda value: value.state == "Ready" and "StartMowing" in value.allowed_commands,
                        "ready with live RTK and odometry")
    assert fixture.send("StartMowing", "frame-start").accepted
    fixture.await_state(lambda value: value.state == "Cutting" and value.confirmed_index >= 3,
                        "ordered cutting credit with TF delayed past the original skew allowance")
    assert not any(event.reason_code == "TRACKING_FRAME_UNAVAILABLE" for event in fixture.events)

    fixture.mode = "map"
    fixture.await_state(lambda value: value.confirmed_index >= 6, "map-qualified controller feedback")
    fixture.mode = "missing"
    until(fixture.unresolved_seen.is_set, "original controller observation with an unavailable frame", timeout=2)
    last_confirmed = fixture.state.confirmed_index
    fixture.mode = "map"
    started = time.monotonic()
    stopped = fixture.await_state(lambda value: value.reason_code == "TRACKING_FRAME_UNAVAILABLE",
                                  "bounded stop despite newer valid controller feedback", timeout=1.5)
    assert time.monotonic() - started < 0.65
    assert stopped.state == "Paused" and stopped.confirmed_index == last_confirmed
    assert not fixture.output.enable_drive and not fixture.output.enable_blade
    assert not any(event.reason_code == "JOB_VERIFIED_COMPLETE" for event in fixture.events)


def seen(markers, marker):
    """Check whether the storage fixture has recorded the named write stage."""
    return markers.exists() and marker in markers.read_text().splitlines()


def pause_pending_ownership(fixture, markers, release):
    """Pause during the ownership write and ensure that no cut goal escapes."""
    fixture.await_state(lambda value: value.state == "Ready" and "StartMowing" in value.allowed_commands,
                        "ready with live RTK and odometry")
    assert fixture.send("StartMowing", "start-before-ownership-pause").accepted
    until(lambda: seen(markers, "ownership begin"), "cutting ownership write in flight")
    permit = fixture.output
    assert permit.enable_blade and not permit.enable_drive and not fixture.cut_requests, permit
    try:
        paused = fixture.command_client.call_async(MissionCommand.Request(
            command="Pause", request_id="pause-during-ownership-write",
        ))
        until(lambda: (output := fixture.output).sequence > permit.sequence
              and not output.enable_blade and not output.enable_drive,
              "new stopped permit while the ownership write is in flight", timeout=2)
        assert not seen(markers, "ownership end") and not paused.done()
    finally:
        release.touch()

    until(paused.done, "pause receipt after release of ownership write")
    assert paused.result().accepted, paused.result()
    stopped = fixture.await_state(lambda value: value.state == "Paused" and value.reason_code == "OPERATOR_PAUSE",
                                  "paused before the cutting goal was submitted")
    assert stopped.job_id and stopped.confirmed_index == 0
    assert seen(markers, "ownership end") and not fixture.pending_action() and not fixture.cut_requests
    return stopped


def storage_scenario(fixture, markers, paused):
    """Check restored progress and blade evidence across delayed checkpoint writes."""
    restored = fixture.await_state(
        lambda value: value.session_id != paused.session_id and value.substate != "PreviousActionPending"
        and (value.state == "Emergency" or (value.state == "Paused" and "Resume" in value.allowed_commands)),
        "restart with the paused job and no action left to recover",
    )
    assert restored.job_id == paused.job_id and restored.confirmed_index == paused.confirmed_index
    assert not fixture.cut_requests and not fixture.pending_action()
    if restored.state == "Emergency":
        assert restored.reason_code == "HARDWARE_STATUS_UNKNOWN", restored
        fixture.await_state(lambda value: "AcknowledgeEmergency" in value.allowed_commands,
                            "fresh hardware status after restart")
        assert fixture.send("AcknowledgeEmergency", "ack-after-ownership-pause").accepted
        fixture.await_state(lambda value: value.state == "Paused" and "Resume" in value.allowed_commands,
                            "acknowledged without resuming the job")
    assert not fixture.cut_requests and not fixture.output.enable_drive and not fixture.output.enable_blade
    assert fixture.send("Resume", "resume-after-ownership-pause").accepted
    until(lambda: seen(markers, "ownership begin"), "cutting action ownership write began")
    assert not fixture.cut_starts and not fixture.output.enable_drive
    until(lambda: seen(markers, "ownership end") and fixture.cut_starts, "durable action ownership and accepted goal")
    until(lambda: seen(markers, "progress begin"), "periodic progress write began")
    assert fixture.output.enable_blade
    fixture.await_state(lambda value: value.state == "Cutting" and value.confirmed_index >= 9
                        and seen(markers, "progress end"),
                        "continued tracking after a checkpoint write longer than the permit lease")
    assert fixture.output.enable_blade
    assert not any(event.reason_code in ("TRACKING_EVIDENCE_INVALID", "BLADE_CONFIRMATION_LOST")
                   for event in fixture.events)

    fixture.wrong_blade_request = True
    stopped = fixture.await_state(lambda value: value.reason_code == "BLADE_CONFIRMATION_LOST",
                                  "uncorrelated blade status correctly classified")
    assert stopped.state == "Paused" and "active blade request" in stopped.detail
    until(lambda: not fixture.output.enable_blade and not fixture.output.enable_drive,
          "blade and drive revoked after request mismatch")


def main():
    """Run tracking and storage scenarios with the supplied mission executable."""
    executable, chart, *delay = map(Path, sys.argv[1:])
    rclpy.init()
    fixture = StorageFixture() if delay else TrackingFixture()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(fixture)
    worker = threading.Thread(target=executor.spin)
    firmware = threading.Thread(target=fixture.run_plant)
    worker.start()
    firmware.start()
    try:
        with tempfile.TemporaryDirectory() as temporary:
            checkpoint = Path(temporary) / "tracking"
            if delay:
                fixture.checkpoint = checkpoint
                pause_markers = Path(temporary) / "paused-checkpoint-delay"
                release = Path(temporary) / "release-ownership"
                markers = Path(temporary) / "checkpoint-delays"
                env = {**os.environ, "LD_PRELOAD": str(delay[0]), "OPENMOWER_TEST_DELAY_CHECKPOINT": str(checkpoint),
                       "OPENMOWER_TEST_DELAY_MARKERS": str(markers)}
                pause_env = {**env, "OPENMOWER_TEST_DELAY_MARKERS": str(pause_markers),
                             "OPENMOWER_TEST_RELEASE_OWNERSHIP": str(release)}
                with mission(executable, chart, checkpoint, env=pause_env):
                    paused = pause_pending_ownership(fixture, pause_markers, release)
                with mission(executable, chart, checkpoint, env=env):
                    storage_scenario(fixture, markers, paused)
            else:
                with mission(executable, chart, checkpoint):
                    scenario(fixture)
    finally:
        fixture.finish_plant.set()
        firmware.join(timeout=3)
        executor.shutdown()
        worker.join(timeout=5)
        fixture.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
