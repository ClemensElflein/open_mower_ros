"""A fresh zero-duty direction guard can delay the start of the powered deadline."""

from pathlib import Path
import sys
import tempfile
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from openmower_interfaces.msg import HardwareStatus

from mission_parity_test import mission
from mission_ros_test import Fixture, until


class DirectionFixture(Fixture):
    def __init__(self):
        super().__init__()
        self.x = -0.15
        self.emergency_active = False
        self.emergency_latched = False
        self.navigation_active = True
        self.direction_wait = False
        self.consume_blade_request = False
        self.motor_responds = False

    def blade_evidence(self, hardware, active):
        super().blade_evidence(hardware, active)
        if hardware.blade_request_state == HardwareStatus.BLADE_POWER_SENT and not self.consume_blade_request:
            # A fresh status still describes an earlier permit when the new one has not been consumed.
            hardware.blade_request_id = max(0, hardware.blade_request_id - 1)

    def measured_blade_rpm(self, active):
        return super().measured_blade_rpm(active) if not self.direction_wait and self.motor_responds else 0.0

    def measured_hardware_fault(self):
        return "HARDWARE_BLADE_DIRECTION_WAIT" if self.direction_wait and self.output.enable_blade else ""


def verify_direction_wait(fixture):
    fixture.await_state(lambda value: value.substate == "WaitingForBladeDirection", "fresh hardware zero-duty guard")
    drive = fixture.enabled_drive_count
    time.sleep(0.75)
    assert fixture.state.substate == "WaitingForBladeDirection", fixture.state
    assert fixture.enabled_drive_count == drive


def scenario(fixture):
    fixture.await_state(lambda value: value.state == "Ready" and "StartMowing" in value.allowed_commands,
                        "ready with live RTK and blade feedback")
    assert fixture.send("StartMowing", "guard-start").accepted
    until(lambda: fixture.output.enable_blade, "first permit issued")
    time.sleep(0.25)
    fixture.direction_wait = True
    fixture.consume_blade_request = True
    verify_direction_wait(fixture)
    fixture.direction_wait = False
    fixture.motor_responds = True
    fixture.await_state(lambda value: value.state == "Cutting", "powered spin-up following the direction wait")
    assert fixture.send("Pause", "post-spinup-pause").accepted
    fixture.await_state(lambda value: "StartRecording" in value.allowed_commands, "idle cutting action")

    fixture.direction_wait = True
    fixture.motor_responds = False
    assert fixture.send("StartRecording", "guard-record", "legacy").accepted
    fixture.await_state(lambda value: value.state == "Recording", "recording enabled")
    fixture.manual_request = 0.0
    time.sleep(0.12)
    fixture.manual_request = 0.15
    fixture.start_manual_mowing("guard-manual")
    verify_direction_wait(fixture)

    fixture.direction_wait = False
    fixture.await_state(lambda value: value.substate == "ManualMowingSpinUp", "hardware power eligible")
    time.sleep(0.15)
    fixture.direction_wait = True
    failed = fixture.await_state(lambda value: value.reason_code == "BLADE_SPINUP_TIMEOUT",
                                 "powered deadline remained bounded after a new zero-duty report", timeout=1.5)
    assert failed.state == "Recording" and not fixture.output.enable_blade

    fixture.manual_request = 0.0
    time.sleep(0.13)
    fixture.manual_request = 0.15
    fixture.start_manual_mowing("perpetual-guard")
    verify_direction_wait(fixture)
    expired = fixture.await_state(lambda value: value.reason_code == "BLADE_DIRECTION_WAIT_TIMEOUT",
                                  "perpetual hardware hold reached its own deadline", timeout=17.0)
    assert expired.state == "Recording" and not fixture.output.enable_blade


def main():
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
                executable, chart, Path(temporary) / "blade-direction", "blade_spinup_seconds:=0.5"):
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
