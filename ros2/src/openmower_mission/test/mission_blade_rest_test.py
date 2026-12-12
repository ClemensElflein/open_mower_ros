"""A cut and manual mowing need measured blade rest before blade-off drive."""

from pathlib import Path
import sys
import tempfile
import threading
import time

from openmower_interfaces.action import PlanCoverage
from openmower_interfaces.msg import CoverageSegment, HardwareStatus
import rclpy
from rclpy.executors import MultiThreadedExecutor

from mission_parity_test import mission
from mission_ros_test import Fixture, until


class CoastFixture(Fixture):
    """Keep simulated rotor speed independent of the current blade command."""

    def __init__(self):
        """Set up independent control of coasting, cached speed and feedback loss."""
        super().__init__()
        self.x = -0.15
        self.emergency_active = False
        self.emergency_latched = False
        self.navigation_active = True
        self.coasting = True
        self.cached_zero = False
        self.suppress_power_rpm = False
        self.blade_energized = False
        self.approach_goals = 0

    def receive(self, message):
        """Remember whether a permit has ever energized the blade."""
        super().receive(message)
        self.blade_energized |= message.enable_blade

    def blade_evidence(self, hardware, output, active):
        """Simulate an old stopped sample inside a fresh hardware status."""
        super().blade_evidence(hardware, output, active)
        if self.cached_zero and hardware.blade_request_state == HardwareStatus.BLADE_REST_CONFIRMED:
            # A cached pre-stop sample is being republished under a new aggregate header.
            hardware.blade_request_state = HardwareStatus.BLADE_REQUEST_NONE

    def measured_blade_rpm(self, output, active):
        """Model residual blade speed after the permit removes power."""
        if self.cached_zero or (self.suppress_power_rpm and output.enable_blade):
            return 0.0
        powered = super().measured_blade_rpm(output, active)
        return powered or (350.0 if self.coasting and self.blade_energized else 0.0)

    def navigate(self, goal):
        """Count approaches to detect motion before confirmed blade rest."""
        self.approach_goals += 1
        return super().navigate(goal)

    def coverage(self, goal):
        """Return a fixed cutting path for the stop and restart checks."""
        cut = CoverageSegment(id="path-0", kind=CoverageSegment.CUT, direction=CoverageSegment.FORWARD)
        transfer = CoverageSegment(id="path-1", kind=CoverageSegment.TRANSFER, direction=CoverageSegment.FORWARD)
        for segment, xs in ((cut, self.samples), (transfer, [0.6, 0.8, 1.0])):
            segment.path.header.frame_id = "map"
            segment.path.poses = [self.pose(x) for x in xs]
            segment.sample_ids = [f"{segment.id}-{index}" for index in range(len(xs))]
        goal.succeed()
        return PlanCoverage.Result(success=True, plan_id="plan:fixture", provider="fixture", provider_version="1",
                                   segments=[cut, transfer])


def assert_stopped(fixture, duration=0.25):
    """Verify that no drive permit or blade command appears during the interval."""
    count = fixture.enabled_drive_count
    time.sleep(duration)
    assert fixture.enabled_drive_count == count and not fixture.output.enable_blade


def scenario(fixture, executable, chart, path):
    """Check blade rest after cutting, restart and manual operation."""
    with mission(executable, chart, path) as process:
        fixture.await_state(lambda value: value.state == "Ready" and "StartMowing" in value.allowed_commands,
                            "first authorized mowing job")
        assert fixture.send("StartMowing", "coast-start").accepted
        held = fixture.await_state(lambda value: value.state == "Transit" and value.segment_index == 1
                                   and value.substate == "WaitingForBladeRest", "coasting cut held before transfer")
        assert fixture.approach_goals == 1
        assert_stopped(fixture)
        process.kill()
        process.wait(timeout=5)

    fixture.feedback_available = False
    with mission(executable, chart, path):
        restored = fixture.await_state(
            lambda value: value.session_id != held.session_id and (
                value.state == "Emergency" or
                (value.state == "Paused" and "StartNavigationTest" in value.allowed_commands)),
            "restored coasting checkpoint")
        if restored.state == "Emergency":
            fixture.await_state(lambda value: "AcknowledgeEmergency" in value.allowed_commands, "fresh restart status")
            assert fixture.send("AcknowledgeEmergency", "acknowledge-coasting-restart").accepted
            fixture.await_state(lambda value: "StartNavigationTest" in value.allowed_commands, "stopped job after ack")
        assert fixture.send("StartNavigationTest", "coast-navigation-test").accepted
        fixture.await_state(lambda value: value.state == "Transit" and value.substate == "WaitingForBladeRest",
                            "unavailable blade feedback could not release a previous permit")
        assert_stopped(fixture)
        assert fixture.approach_goals == 1
        fixture.feedback_available = True
        fixture.cached_zero = True
        assert_stopped(fixture)
        fixture.cached_zero = False
        assert_stopped(fixture)
        fixture.coasting = False
        fixture.await_state(lambda value: value.state == "NavigationTest" and fixture.output.enable_drive,
                            "fresh measured blade rest released blade-off navigation")
        fixture.await_state(lambda value: value.reason_code == "BLADE_OFF_TEST_FINISHED", "blade-off route finished")

        assert fixture.send("StartRecording", "coast-recording", "paused").accepted
        fixture.await_state(lambda value: value.state == "Recording", "recording enabled")
        fixture.manual_request = 0.0
        time.sleep(0.10)
        fixture.manual_request = 0.15
        fixture.suppress_power_rpm = True
        fixture.start_manual_mowing("coast-manual")
        until(lambda: fixture.output.enable_blade, "authorized manual blade")
        fixture.coasting = True
        fixture.cached_zero = True
        assert fixture.send("StopManualMowing", "coast-manual-stop").accepted
        fixture.manual_request = 0.0
        time.sleep(0.15)
        fixture.manual_request = 0.15
        assert_stopped(fixture)
        fixture.cached_zero = False
        fixture.coasting = False
        until(lambda: fixture.output.enable_drive and not fixture.output.enable_blade,
              "manual drive resumed after fresh measured blade rest")


def main():
    """Run blade-stop scenarios with the installed mission graph."""
    executable, chart = map(Path, sys.argv[1:])
    rclpy.init()
    fixture = CoastFixture()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(fixture)
    worker = threading.Thread(target=executor.spin)
    firmware = threading.Thread(target=fixture.run_plant)
    worker.start()
    firmware.start()
    try:
        with tempfile.TemporaryDirectory() as temporary:
            scenario(fixture, executable, chart, Path(temporary) / "blade-rest")
    finally:
        fixture.finish_plant.set()
        firmware.join(timeout=3)
        executor.shutdown()
        worker.join(timeout=5)
        fixture.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
