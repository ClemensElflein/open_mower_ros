"""Fresh start evidence can expire while the job checkpoint is being synced."""

import os
from pathlib import Path
import sys
import tempfile
import threading
import time

from openmower_interfaces.srv import MissionCommand
import rclpy
from rclpy.executors import MultiThreadedExecutor

from mission_parity_test import mission
from mission_ros_test import Fixture, until


def scenario(fixture, executable, chart, delay, directory):
    """Expire blade feedback during the initial save and resume the same paused job."""
    checkpoint = directory / "checkpoint"
    markers = directory / "checkpoint-delay"
    release = directory / "release-start"
    env = {**os.environ, "LD_PRELOAD": str(delay), "OPENMOWER_TEST_DELAY_CHECKPOINT": str(checkpoint),
           "OPENMOWER_TEST_DELAY_MARKERS": str(markers), "OPENMOWER_TEST_RELEASE_START": str(release)}
    settings = ("mode:=auto", "charge_ready_seconds:=0.1")
    request_id = "start-with-expiring-blade-feedback"
    with mission(executable, chart, checkpoint, *settings, env=env):
        fixture.await_state(lambda value: value.state == "Docked" and "StartMowing" in value.allowed_commands,
                            "docked with fresh start evidence")
        start = fixture.command_client.call_async(MissionCommand.Request(command="StartMowing", request_id=request_id))
        try:
            until(lambda: markers.exists() and "start begin" in markers.read_text(),
                  "new job checkpoint blocked in fsync")
            # The mission callback cannot consume new samples while blocked.
            # Cross the 500 ms blade threshold while pose and hardware remain fresh.
            time.sleep(0.55)
            assert not start.done()
            assert fixture.enabled_drive_count == fixture.enabled_blade_count == 0
        finally:
            release.touch()

        until(start.done, "durable start rejection")
        rejected = start.result()
        assert not rejected.accepted and rejected.reason_code == "BLADE_CONFIRMATION_UNAVAILABLE", rejected
        paused = fixture.await_state(lambda value: value.state == "Paused" and "Resume" in value.allowed_commands,
                                      "fresh feedback with the interrupted job still paused")
        assert paused.job_id and paused.area_id == "lawn" and not paused.plan_id
        event = until(lambda: next((event for event in fixture.events if event.request_id == request_id), None),
                      "start rejection transition")
        assert event.state == "Paused" and event.reason_code == rejected.reason_code and event.job_id == paused.job_id
        assert fixture.send("StartMowing", request_id) == rejected
        time.sleep(0.25)
        assert fixture.state.state == "Paused" and fixture.enabled_drive_count == fixture.enabled_blade_count == 0

    with mission(executable, chart, checkpoint, *settings):
        restored = fixture.await_state(
            lambda value: value.session_id != paused.session_id and value.state == "Paused"
            and "Resume" in value.allowed_commands, "same interrupted job after restart",
        )
        assert restored.job_id == paused.job_id and restored.confirmed_index == 0
        assert fixture.send("StartMowing", request_id) == rejected
        assert fixture.enabled_drive_count == fixture.enabled_blade_count == 0
        assert fixture.send("Resume", "resume-with-fresh-blade-feedback").accepted
        resumed = fixture.await_state(lambda value: value.state == "Undocking", "separately authorized undock")
        assert resumed.job_id == paused.job_id and resumed.reason_code == "MOWING_AUTHORIZED"


def main():
    """Run the start check with a controlled delay in checkpoint storage."""
    executable, chart, delay = map(Path, sys.argv[1:])
    rclpy.init()
    fixture = Fixture()
    fixture.emergency_active = fixture.emergency_latched = False
    fixture.navigation_active = True
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(fixture)
    worker = threading.Thread(target=executor.spin)
    firmware = threading.Thread(target=fixture.run_plant)
    worker.start()
    firmware.start()
    try:
        with tempfile.TemporaryDirectory() as temporary:
            scenario(fixture, executable, chart, delay, Path(temporary))
    finally:
        fixture.finish_plant.set()
        firmware.join(timeout=3)
        executor.shutdown()
        worker.join(timeout=5)
        fixture.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
