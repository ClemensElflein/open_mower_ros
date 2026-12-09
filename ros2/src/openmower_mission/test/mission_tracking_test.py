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
import rclpy
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from tf2_ros import TransformBroadcaster

from mission_parity_test import mission
from mission_ros_test import Fixture, until


class TrackingFixture(Fixture):
    samples = [index * 0.1 for index in range(18)]

    def __init__(self):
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
        super().plant()
        transform = TransformStamped()
        transform.header.stamp = (self.get_clock().now() - self.delay).to_msg()
        transform.header.frame_id = "map"
        transform.child_frame_id = "tracking_odom"
        transform.transform.rotation.w = 1.0
        self.transforms.sendTransform(transform)

    def tracking_pose(self):
        pose = super().tracking_pose()
        if self.mode == "delayed":
            pose.header.frame_id = "tracking_odom"
        if self.mode == "missing":
            pose.header.frame_id = "unknown_controller_frame"
            self.unresolved_seen.set()
        return pose


class StorageFixture(TrackingFixture):
    def __init__(self):
        super().__init__()
        self.mode = "map"
        self.checkpoint = None
        self.wrong_blade_request = False

    def blade_evidence(self, hardware, active):
        super().blade_evidence(hardware, active)
        if self.wrong_blade_request and hardware.blade_request_state == HardwareStatus.BLADE_POWER_SENT:
            hardware.blade_request_id = 0

    def follow(self, goal):
        if goal.request.goal_checker_id == "cut_goal_checker":
            identity = shlex.split(self.checkpoint.read_text().splitlines()[1])[9]
            assert identity == f"follow_path:{bytes(goal.goal_id.uuid).hex()}", identity
        return super().follow(goal)


def scenario(fixture):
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


def storage_scenario(fixture, markers):
    def seen(marker):
        return markers.exists() and marker in markers.read_text().splitlines()

    fixture.await_state(lambda value: value.state == "Ready" and "StartMowing" in value.allowed_commands,
                        "ready with live RTK and odometry")
    assert fixture.send("StartMowing", "slow-checkpoint").accepted
    until(lambda: seen("ownership begin"), "cutting action ownership write began")
    assert not fixture.cut_starts and not fixture.output.enable_drive
    until(lambda: seen("ownership end") and fixture.cut_starts, "durable action ownership and accepted goal")
    until(lambda: seen("progress begin"), "periodic progress write began")
    assert fixture.output.enable_blade
    fixture.await_state(lambda value: value.state == "Cutting" and value.confirmed_index >= 9 and seen("progress end"),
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
                markers = Path(temporary) / "checkpoint-delays"
                env = {**os.environ, "LD_PRELOAD": str(delay[0]), "OPENMOWER_TEST_DELAY_CHECKPOINT": str(checkpoint),
                       "OPENMOWER_TEST_DELAY_MARKERS": str(markers)}
                with mission(executable, chart, checkpoint, env=env):
                    storage_scenario(fixture, markers)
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
