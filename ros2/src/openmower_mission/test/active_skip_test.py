"""Skip active cuts only after their goal stops and a fresh map read confirms the job."""

import argparse
import json
from pathlib import Path
import subprocess
import tempfile
import threading

from action_msgs.msg import GoalStatus
from openmower_interfaces.action import PlanCoverage
from openmower_interfaces.msg import CoverageSegment
import rclpy
from rclpy.executors import MultiThreadedExecutor

from mission_ros_test import Fixture, until


class SkipFixture(Fixture):
    """Provide two lawns and distinguish each segment by its first sample."""

    def __init__(self):
        """Give successive cutting goals distinct samples so a skip is observable."""
        super().__init__()
        self.next_samples = [0.65, 0.9, 1.15, 1.4]
        self.cut_goals = []

    def get_map(self, request, reply):
        """Add a second lawn to the mission fixture."""
        reply = super().get_map(request, reply)
        document = json.loads(reply.map_json)
        current = document["areas"][0]
        document["areas"].append({**current, "id": "next-lawn"})
        reply.map_json = json.dumps(document)
        return reply

    def coverage(self, goal):
        """Return identifiable cutting segments for the selected area."""
        request = goal.request
        assert request.area_id == "lawn" and request.map_revision == "fixture-map-v1"
        segments = []
        for index, samples in enumerate((self.samples, self.next_samples)):
            segment = CoverageSegment(id=f"path-{index}", kind=CoverageSegment.CUT,
                                      direction=CoverageSegment.FORWARD)
            segment.path.header.frame_id = "map"
            segment.path.poses = [self.pose(x) for x in samples]
            segment.sample_ids = [f"sample-{index}-{offset}" for offset in range(len(samples))]
            segments.append(segment)
        goal.succeed()
        return PlanCoverage.Result(success=True, plan_id="plan:fixture", provider="fixture", provider_version="1",
                                   segments=segments)

    def follow(self, goal):
        """Track active cuts separately from approach and dock goals."""
        if goal.request.goal_checker_id == "cut_goal_checker":
            self.cut_goals.append(bytes(goal.goal_id.uuid).hex())
        return super().follow(goal)


def assert_skip(fixture, command, reason, active, identifier):
    """Require cancellation and map confirmation before committing a skip."""
    goal = fixture.cut_goals[-1]
    result = fixture.send(command, f"skip-{identifier}")
    assert result.accepted, result
    requested = until(lambda: next((event for event in fixture.events
                                    if event.reason_code == "SKIP_REQUESTED"
                                    and event.request_id == f"skip-{identifier}"), None),
                      "skip request transition")
    assert requested.state == "Paused" and requested.confirmed_index >= active.confirmed_index > 0, requested
    until(lambda: not fixture.output.enable_drive and not fixture.output.enable_blade, "immediate inhibit")
    drive_count, blade_count = fixture.enabled_drive_count, fixture.enabled_blade_count
    until(lambda: fixture.goal_states.get(goal) == GoalStatus.STATUS_CANCELED, "owned cut canceled")
    assert goal in fixture.cancelled_uuids
    finished = fixture.await_state(lambda value: value.reason_code == reason, "durable skip on fresh map")
    assert finished.session_id == active.session_id and finished.job_id == active.job_id
    assert finished.state == "Paused" and finished.confirmed_index == 0
    assert fixture.enabled_drive_count == drive_count and fixture.enabled_blade_count == blade_count
    return finished


def scenario(fixture, executable, chart, directory):
    """Check segment and area skips while preserving the active job."""
    process = subprocess.Popen([executable, "--ros-args", "-p", f"chart_path:={chart}",
                                "-p", f"checkpoint_path:={directory / 'active-skip'}",
                                "-p", "publish_yasmin_viewer:=false", "-p", "enable_mower:=true"])
    try:
        until(fixture.command_client.service_is_ready, "mission commands")
        fixture.await_state(lambda state: state.state == "Emergency", "initial trip")
        fixture.emergency_active = False
        fixture.navigation_active = True
        fixture.await_state(lambda state: "AcknowledgeEmergency" in state.allowed_commands, "hardware cause clear")
        assert fixture.send("AcknowledgeEmergency", "skip-ack").accepted
        fixture.await_state(lambda state: state.state == "Docked" and "StartMowing" in state.allowed_commands,
                            "acknowledged, inhibited")
        assert not fixture.enabled_drive_count and not fixture.enabled_blade_count

        assert fixture.send("StartMowing", "skip-start").accepted
        first = fixture.await_state(lambda state: state.state == "Cutting" and state.confirmed_index >= 1,
                                    "first segment with independent cutting credit")
        assert first.segment_index == 0 and first.area_id == "lawn"
        next_segment = assert_skip(fixture, "SkipSegment", "SEGMENT_SKIPPED", first, "first")
        assert next_segment.segment_index == 1 and next_segment.area_id == "lawn"

        fixture.await_state(lambda state: "Resume" in state.allowed_commands, "resume readiness")
        assert fixture.send("Resume", "resume-next-segment").accepted
        second = fixture.await_state(lambda state: state.state == "Cutting" and state.segment_index == 1
                                     and state.confirmed_index >= 1, "next segment moving on the same mission")
        assert second.session_id == first.session_id and second.job_id == first.job_id
        assert fixture.cut_starts == [fixture.samples[0], fixture.next_samples[0]], fixture.cut_starts
        next_area = assert_skip(fixture, "SkipArea", "AREA_SKIPPED", second, "area")
        assert next_area.segment_index == 0 and next_area.area_id == "next-lawn"
    finally:
        if process.poll() is None:
            process.terminate()
            process.wait(timeout=5)
    assert process.returncode == 0


def main():
    """Run the installed mission node against the two-lawn fixture."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("executable", type=Path)
    parser.add_argument("chart", type=Path)
    cli = parser.parse_args()
    rclpy.init()
    fixture = SkipFixture()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(fixture)
    worker = threading.Thread(target=executor.spin)
    firmware = threading.Thread(target=fixture.run_plant)
    worker.start()
    firmware.start()
    try:
        with tempfile.TemporaryDirectory() as directory:
            scenario(fixture, cli.executable, cli.chart, Path(directory))
    finally:
        fixture.finish_plant.set()
        firmware.join(timeout=3)
        executor.shutdown()
        worker.join(timeout=5)
        fixture.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
