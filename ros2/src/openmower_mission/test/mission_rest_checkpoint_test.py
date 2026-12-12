"""Hold a confirmed blade stop's checkpoint write while the mission stays responsive."""

from collections import deque
from copy import deepcopy
import os
from pathlib import Path
import shlex
import sys
import tempfile
import threading

from openmower_interfaces.msg import HardwareStatus
from openmower_interfaces.srv import GetMissionState
import rclpy
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rosgraph_msgs.msg import Clock

from mission_blade_rest_test import CoastFixture
from mission_parity_test import mission
from mission_ros_test import until


class RestCheckpointFixture(CoastFixture):
    """Decouple ROS observation time from the duration of a blocked checkpoint write."""

    def __init__(self):
        """Collect permit history and pose samples on a controllable ROS clock."""
        super().__init__()
        self.permits = []
        self.inspect = self.create_client(GetMissionState, "mission/get_state")
        self.clock_publisher = self.create_publisher(Clock, "/clock", 1)
        self.clock_hold = None
        self.published_clock = self.get_clock().now()
        self.tracking_poses = deque(maxlen=32)
        self.hardware_observation = None

    def receive(self, message):
        """Retain every actuator command so a transient enable cannot go unnoticed."""
        super().receive(message)
        self.permits.append(message)

    def plant(self):
        """Advance the simulated clock and retain the corresponding tracking pose."""
        clock = self.clock_hold or self.get_clock().now()
        self.clock_publisher.publish(Clock(clock=clock.to_msg()))
        self.published_clock = clock
        super().plant()
        self.tracking_poses.appendleft(self.pose(self.x))

    def message_stamp(self):
        """Stamp observations with the clock value published to the mission."""
        return self.published_clock.to_msg()

    def tracking_pose(self):
        """Pick a pose from a clock tick already visible to the mission."""
        # Action feedback can arrive before /clock. Use a real fixture pose
        # from a clock tick the mission has already applied.
        acknowledged = stamp_ns(self.state)
        return next((pose for pose in tuple(self.tracking_poses) if stamp_ns(pose) <= acknowledged), None)

    def blade_evidence(self, hardware, output, active):
        """Cache the hardware sample for later controlled delivery."""
        super().blade_evidence(hardware, output, active)
        self.hardware_observation = hardware

    def hold_future_rest(self, request_id):
        """Freeze the stream and prepare a slightly future-dated rest observation."""
        self.publish_hardware = False
        self.clock_hold = epoch = self.get_clock().now()
        until(lambda: stamp_ns(self.state) == epoch.nanoseconds, "mission receives held ROS clock", timeout=0.5)
        observation = deepcopy(self.hardware_observation)
        assert observation.blade_request_state == HardwareStatus.BLADE_REST_CONFIRMED
        assert observation.blade_request_id == request_id
        observation.header.stamp = (epoch + Duration(seconds=0.08)).to_msg()
        self.hardware_pub.publish(observation)
        return observation


def stamp_ns(message):
    """Convert a ROS header stamp to integer nanoseconds."""
    stamp = message.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def rest_required(checkpoint):
    """Read the persistent blade-rest requirement from the job record."""
    return shlex.split(checkpoint.read_text().splitlines()[1])[-1] == "1"


def assert_inhibited(fixture, start_index, request_id):
    """Check that every permit stays disabled and retains the stop request ID."""
    commands = fixture.permits[start_index:]
    assert len(commands) >= 5
    assert all(not command.enable_drive and not command.enable_blade for command in commands)
    assert all(command.blade_request_id == request_id for command in commands)


def scenario(fixture, executable, chart, delay, directory, *, fail_write):
    """Check permit renewal and the durable stop requirement during a blocked write."""
    checkpoint = directory / "checkpoint"
    markers = directory / "checkpoint-delays"
    release = directory / "release-blade-rest"
    env = {**os.environ, "LD_PRELOAD": str(delay), "OPENMOWER_TEST_DELAY_CHECKPOINT": str(checkpoint),
           "OPENMOWER_TEST_DELAY_MARKERS": str(markers), "OPENMOWER_TEST_RELEASE_BLADE_REST": str(release)}
    if fail_write:
        env["OPENMOWER_TEST_FAIL_BLADE_REST"] = "1"

    with mission(executable, chart, checkpoint, "use_sim_time:=true", env=env):
        fixture.await_state(lambda value: value.state == "Ready" and "StartMowing" in value.allowed_commands,
                            "first authorized mowing job")
        assert fixture.send("StartMowing", "rest-checkpoint-start").accepted
        held = fixture.await_state(lambda value: value.state == "Transit" and value.segment_index == 1
                                   and value.substate == "WaitingForBladeRest", "coasting cut held before transfer")
        assert rest_required(checkpoint)
        rest_request = until(lambda: fixture.output.blade_request_id if not fixture.output.enable_blade else 0,
                             "nonzero blade rest request")
        initial_approach_goals = fixture.approach_goals
        fixture.coasting = False
        try:
            until(lambda: markers.exists() and "blade rest begin" in markers.read_text(),
                  "blade rest checkpoint blocked in fsync")
            hold_started = fixture.get_clock().now().nanoseconds
            start_index = len(fixture.permits)
            inspect = fixture.inspect.call_async(GetMissionState.Request())
            until(inspect.done, "mission inspection while blade rest checkpoint is blocked", timeout=0.8)
            assert inspect.result().state.job_id == held.job_id

            # Keep the write blocked beyond the mission's one-second sensor
            # freshness limit and require newly stamped inhibited heartbeats.
            until(lambda: stamp_ns(fixture.output) >= hold_started + 1_100_000_000
                  and stamp_ns(fixture.state) >= hold_started + 1_000_000_000,
                  "mission and command heartbeats during blocked rest persistence", timeout=1.6)
            assert_inhibited(fixture, start_index, rest_request)
            assert fixture.state.state == "Transit" and fixture.state.segment_index == 1
            assert fixture.state.substate == "WaitingForBladeRest"
            assert fixture.approach_goals == initial_approach_goals
            assert rest_required(checkpoint), "The durable blade-rest guard cleared before the write finished"

            if not fail_write:
                # This stamp is valid under the 100 ms future tolerance. Hold
                # ROS time so committing the write cannot overtake the stamp.
                prior_rest = fixture.hold_future_rest(rest_request)
                sequence = fixture.output.sequence
                until(lambda: fixture.output.sequence >= sequence + 3,
                      "heartbeats after the future-dated precommit evidence arrived", timeout=0.5)
            assert_inhibited(fixture, start_index, rest_request)
        finally:
            release.touch()

        if fail_write:
            fixture.await_state(lambda value: value.state == "Paused" and value.reason_code == "CHECKPOINT_UNAVAILABLE",
                                "durable rest failure reported with motion inhibited")
            assert rest_required(checkpoint)
            assert not any(command.enable_drive or command.enable_blade for command in fixture.permits[start_index:])
        else:
            try:
                until(lambda: "blade rest end" in markers.read_text(), "blade rest clear persisted")
                fixture.hardware_pub.publish(prior_rest)
                sequence = fixture.output.sequence
                until(lambda: fixture.output.sequence >= sequence + 3,
                      "inhibited heartbeats with repeated precommit evidence", timeout=0.5)
                assert_inhibited(fixture, start_index, rest_request)
            finally:
                fixture.cached_zero = True
                fixture.clock_hold = None
                fixture.publish_hardware = True

            until(lambda: rest_required(checkpoint), "durable rest guard restored after confirmation was withdrawn")
            persisted = fixture.get_clock().now().nanoseconds
            until(lambda: stamp_ns(fixture.output) >= persisted + 250_000_000,
                  "inhibited heartbeats after persistence without fresh matching rest evidence")
            assert_inhibited(fixture, start_index, rest_request)
            assert fixture.approach_goals == initial_approach_goals
            fixture.cached_zero = False
            until(lambda: fixture.output.enable_drive, "fresh transfer drive after durable blade rest")
            assert not fixture.output.enable_blade
            assert not rest_required(checkpoint)
            assert not any(event.reason_code == "LOCALIZATION_NOT_READY" for event in fixture.events)


def main():
    """Run successful and failed checkpoint writes against the simulated clock."""
    executable, chart, delay = map(Path, sys.argv[1:4])
    rclpy.init()
    fixture = RestCheckpointFixture()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(fixture)
    worker = threading.Thread(target=executor.spin)
    firmware = threading.Thread(target=fixture.run_plant)
    worker.start()
    firmware.start()
    try:
        with tempfile.TemporaryDirectory() as temporary:
            scenario(fixture, executable, chart, delay, Path(temporary), fail_write="--fail-write" in sys.argv[4:])
    finally:
        fixture.finish_plant.set()
        firmware.join(timeout=3)
        executor.shutdown()
        worker.join(timeout=5)
        fixture.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
