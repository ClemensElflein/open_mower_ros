"""A fresh zero-duty direction guard can delay the start of the powered deadline."""

from pathlib import Path
import sys
import tempfile
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.time import Time
from openmower_interfaces.msg import HardwareStatus

from mission_parity_test import mission
from mission_ros_test import Fixture, until


#: Time allowed in seconds for the test blade to reach speed after power.
SPINUP_SECONDS = 0.5


class DirectionFixture(Fixture):
    """Model the interval between a direction request and applied blade power."""

    def __init__(self):
        """Prepare selectable feedback for the direction and spin-up phases."""
        super().__init__()
        self.x = -0.15
        self.emergency_active = False
        self.emergency_latched = False
        self.navigation_active = True
        self.blade_report = "previous_request"
        self.reported_blade = HardwareStatus()

    def blade_evidence(self, hardware, output, active):
        """Report a previous request, a direction wait or confirmed blade speed."""
        super().blade_evidence(hardware, output, active)
        if hardware.blade_request_state == HardwareStatus.BLADE_POWER_SENT:
            report = self.blade_report
            if report == "previous_request":
                # The adapter is still reporting power for the preceding permit.
                hardware.blade_request_id -= 1
            elif report == "direction_guard":
                hardware.fault_code = "HARDWARE_BLADE_DIRECTION_WAIT"
                hardware.blade_request_state = HardwareStatus.BLADE_DIRECTION_WAIT
                hardware.blade_rpm_after_power = False
            elif report == "at_speed":
                hardware.blade_rpm = super().measured_blade_rpm(output, active)
        self.reported_blade = hardware

    def measured_blade_rpm(self, _output, _active):
        """Keep the simulated blade at rest until the selected feedback reports speed."""
        return 0.0


def wait_for_direction_guard(fixture, state, phase, revision=None):
    """Require one stable blade request and no drive during the direction wait."""
    held = fixture.await_state(
        lambda value: value.state == state and value.substate == "WaitingForBladeDirection"
        and (revision is None or value.revision == revision),
        f"{phase}: fresh hardware zero-duty guard", timeout=3,
    )
    permit = fixture.output
    assert permit.enable_blade and permit.blade_request_id, (phase, held, permit)
    drive = fixture.enabled_drive_count
    time.sleep(SPINUP_SECONDS + 0.25)
    assert fixture.state.revision == held.revision and fixture.state.substate == held.substate, (phase, fixture.state)
    output = fixture.output
    assert output.enable_blade and output.blade_request_id == permit.blade_request_id, (phase, output)
    assert fixture.enabled_drive_count == drive, (phase, fixture.output)
    return permit


def wait_for_blade_rest(fixture, permit, phase):
    """Wait for a stopped permit with the blade request cleared."""
    until(lambda: (output := fixture.output).sequence > permit.sequence
          and not output.enable_drive and not output.enable_blade and output.blade_request_id == 0,
          f"{phase}: measured blade rest cleared the stop request", timeout=3)


def start_manual_guard(fixture, phase):
    """Apply a fresh manual input and capture the resulting direction wait."""
    fixture.manual_request = 0.0
    time.sleep(0.12)
    fixture.manual_request = 0.15
    reply = fixture.start_manual_mowing(phase)
    return wait_for_direction_guard(fixture, "Recording", phase, reply.revision)


def scenario(fixture):
    """Check automatic and manual starts with delayed and mismatched blade reports."""
    fixture.await_state(lambda value: value.state == "Ready" and "StartMowing" in value.allowed_commands,
                        "ready with live RTK and blade feedback")
    assert fixture.send("StartMowing", "guard-start").accepted
    first = until(lambda: (output := fixture.output).enable_blade and output, "automatic blade permit issued")
    stale = until(lambda: (status := fixture.reported_blade).blade_request_id == first.blade_request_id - 1
                  and status.blade_request_state == HardwareStatus.BLADE_POWER_SENT and status,
                  "automatic spin-up: fresh power report for the preceding request", timeout=3)
    fixture.await_state(lambda value: value.state == "SpinUp"
                        and Time.from_msg(value.header.stamp) > Time.from_msg(stale.header.stamp),
                        "automatic spin-up: mission tick with preceding-request evidence", timeout=3)
    fixture.blade_report = "direction_guard"
    wait_for_direction_guard(fixture, "SpinUp", "automatic spin-up")
    fixture.blade_report = "at_speed"
    fixture.await_state(lambda value: value.state == "Cutting", "powered spin-up following the direction wait")
    assert fixture.send("Pause", "post-spinup-pause").accepted
    fixture.await_state(lambda value: "StartRecording" in value.allowed_commands, "idle cutting action")
    wait_for_blade_rest(fixture, first, "automatic pause")

    fixture.blade_report = "direction_guard"
    assert fixture.send("StartRecording", "guard-record", "paused").accepted
    fixture.await_state(lambda value: value.state == "Recording", "recording enabled")
    manual = start_manual_guard(fixture, "guard-manual")
    drive = fixture.enabled_drive_count
    fixture.blade_report = "powered_without_rpm"
    until(lambda: (status := fixture.reported_blade).blade_request_id == manual.blade_request_id
          and status.blade_request_state == HardwareStatus.BLADE_POWER_SENT,
          "guard-manual: fresh power report without blade motion", timeout=3)
    fixture.await_state(lambda value: value.substate == "ManualMowingSpinUp",
                        "guard-manual: mission saw the end of the direction guard", timeout=3)
    fixture.blade_report = "direction_guard"
    fixture.await_state(lambda value: value.state == "Recording" and value.substate == "WaitingForBladeDirection",
                        "guard-manual: direction guard returned during the powered interval", timeout=3)
    fixture.await_state(lambda value: value.state == "Recording" and value.reason_code == "BLADE_SPINUP_TIMEOUT",
                        "guard-manual: powered deadline remained bounded after a new zero-duty report", timeout=2)
    wait_for_blade_rest(fixture, manual, "guard-manual timeout")
    assert fixture.enabled_drive_count == drive, fixture.output

    restarted = start_manual_guard(fixture, "perpetual-guard")
    assert restarted.blade_request_id > manual.blade_request_id, restarted
    drive = fixture.enabled_drive_count
    fixture.await_state(lambda value: value.state == "Recording" and value.reason_code == "BLADE_DIRECTION_WAIT_TIMEOUT",
                        "perpetual-guard: hardware hold reached its own deadline", timeout=17)
    wait_for_blade_rest(fixture, restarted, "perpetual-guard timeout")
    assert fixture.enabled_drive_count == drive, fixture.output


def main():
    """Run the direction checks with a short, controlled spin-up deadline."""
    executable, chart = map(Path, sys.argv[1:])
    rclpy.init()
    fixture = DirectionFixture()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(fixture)
    worker = threading.Thread(target=executor.spin)
    firmware = threading.Thread(target=fixture.run_plant)
    worker.start()
    firmware.start()
    try:
        with tempfile.TemporaryDirectory() as temporary, mission(
                executable, chart, Path(temporary) / "blade-direction", f"blade_spinup_seconds:={SPINUP_SECONDS}"):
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
