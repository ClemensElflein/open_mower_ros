"""A delayed TF can resolve the original cutting observation or stop the cut."""

from pathlib import Path
import sys
import tempfile
import threading
import time

from geometry_msgs.msg import TransformStamped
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


def main():
    executable, chart = map(Path, sys.argv[1:])
    rclpy.init()
    fixture = TrackingFixture()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(fixture)
    worker = threading.Thread(target=executor.spin)
    firmware = threading.Thread(target=fixture.run_plant)
    worker.start()
    firmware.start()
    try:
        with tempfile.TemporaryDirectory() as temporary, mission(executable, chart, Path(temporary) / "tracking"):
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
