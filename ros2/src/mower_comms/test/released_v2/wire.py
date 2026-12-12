"""Qualify released V2 schemas between independent xbot firmware and ROS 2 processes."""

import argparse
import contextlib
import json
import math
from pathlib import Path
import sys
import tempfile
import time

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TwistStamped
from openmower_interfaces.msg import ActuatorCommand, HardwareStatus, HardwareTelemetry
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from wire_telemetry import args as ros_args, child, wait


#: Robot variant shared by the firmware fixture and the ROS supervisor.
ROBOT = "YardForce-V4"
#: Distance between the two drive wheels, in meters.
TRACK_METERS = 0.46
#: Retain the latest hardware sample for late subscribers.
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def run(fixture, comms, release, artifacts, *, major=True, supported=True):
    """Check telemetry and command acceptance against one released firmware schema."""
    work = Path(tempfile.mkdtemp(prefix=f"{release}-", dir=artifacts))
    malformed = work / "malformed"
    voltage_missing = work / "voltage-missing"
    pushed = work / "pushed"
    rpm_missing = work / "rpm-missing"
    input_config = work / "input.json"
    input_config.write_text("{}\n")
    fixture_log = work / "firmware.log"
    with contextlib.ExitStack() as stack:
        node = rclpy.create_node("released_wire_observer")
        stack.callback(node.destroy_node)
        status, telemetry, twists, diagnostics = [], [], [], []
        node.create_subscription(HardwareStatus, "hardware/status", status.append, LATCHED)
        node.create_subscription(HardwareTelemetry, "hardware/telemetry", telemetry.append, LATCHED)
        node.create_subscription(TwistStamped, "hardware/twist", twists.append, qos_profile_sensor_data)
        node.create_subscription(DiagnosticArray, "diagnostics", diagnostics.append, 10)
        command = node.create_publisher(ActuatorCommand, "hardware/command", qos_profile_sensor_data)
        firmware = child(stack, [fixture, release, malformed, voltage_missing, pushed, rpm_missing, ROBOT,
                                 "major-1" if major else "no-major"], fixture_log)
        supervisor = child(stack, [comms, *ros_args({
            "firmware_variant": ROBOT, "commissioned": "true", "enable_input": "false", "enable_gps": "false",
            "enable_bms": "true", "enable_blade": "true", "blade_reversible": "false",
            "battery_empty_voltage": 23.0, "battery_full_voltage": 29.0,
            "wheel_distance_m": TRACK_METERS, "wheel_ticks_per_m": 1000.0,
            "battery_critical_low_voltage": 21.0, "battery_critical_high_voltage": 30.0,
            "input_config_file": input_config, "emergency_latch_file": work / "latch",
        })], work / "comms.log")

        def await_wire(predicate, seconds=17):
            """Wait for ROS evidence while checking that both peers are still running."""
            assert firmware.poll() is None, fixture_log
            wait(predicate, node, supervisor, work, seconds=seconds)

        def hardware_diagnostic():
            """Return the newest hardware report, or None before the first update."""
            return next((report for item in reversed(diagnostics) for report in item.status
                         if report.name == "OpenMower hardware"), None)

        def observed_firmware():
            """Read the board ID and advertised version from the hardware report."""
            report = hardware_diagnostic()
            if report:
                return report.hardware_id, {kv.key: kv.value for kv in report.values}.get("firmware")
            return None

        await_wire(lambda: f"Configured robot {ROBOT}" in fixture_log.read_text())
        if not major or not supported:
            reported_version = release if major else "unknown"
            await_wire(lambda: status and status[-1].fault_code == "XBOT_FIRMWARE_PENDING" and twists
                       and observed_firmware() == ("v2", reported_version))
            for sequence in range(10):
                request = ActuatorCommand(session_id=status[-1].session_id, sequence=sequence + 1,
                                          enable_drive=True, enable_blade=True)
                request.header.stamp = node.get_clock().now().to_msg()
                request.twist.linear.x = 0.125
                command.publish(request)
                end = time.monotonic() + 0.06
                while time.monotonic() < end:
                    rclpy.spin_once(node, timeout_sec=0.02)
            assert not any(row.online or row.drive_ready or row.blade_feedback_valid for row in status), status[-1]
            assert all(row.twist.linear.x == 0.0 for row in twists)
            assert "Mower duty " not in fixture_log.read_text() and "Nonzero drive command" not in fixture_log.read_text()
            pushed.touch()
            await_wire(lambda: twists[-1].twist.linear.x == 0.2)
            assert all(math.isnan(row.twist.angular.z) for row in twists), twists[-1]
            if major:
                values = {row.key: row.value for row in hardware_diagnostic().values}
                assert "verified wheel-rate convention" in values["wheel yaw"], values
            print(f"{release}: motion stayed inhibited and observed wheel yaw stayed unknown", flush=True)
            return

        await_wire(lambda: status and status[-1].online and status[-1].drive_ready and status[-1].blade_feedback_valid
                   and telemetry and telemetry[-1].left_esc.status_valid and observed_firmware() == (ROBOT, release))
        sample = telemetry[-1]
        assert sample.left_esc.status_valid and sample.left_esc.status == 200 and sample.left_esc.ticks == 10123
        assert sample.right_esc.status_valid and sample.right_esc.status == 201 and sample.right_esc.ticks == 10456
        assert sample.left_esc.temperature_pcb == 33.25 and sample.right_esc.current == 2.25
        assert sample.mower_esc.rpm == 0 and sample.mower_esc.temperature_pcb == 39.0
        assert math.isnan(sample.mower_esc.temperature_motor)
        assert sample.charger.battery_voltage_adc == 27.375
        if release == "v1.5.0":
            await_wire(lambda: telemetry[-1].bms.identity_json and telemetry[-1].bms.raw_status_valid)
            pack = telemetry[-1].bms
            assert pack.available and pack.status_valid and pack.cycle_count_valid and pack.cycle_count == 74
            assert pack.voltage == 27.25 and pack.current == -1.25 and pack.temperature == 21.5
            assert json.loads(pack.identity_json) == {"name": "wire fixture"}
            assert pack.raw_status == 0x2504 and list(pack.cell_voltages) == [3.5, 3.75]
        else:
            assert not sample.bms.available and not sample.bms.identity_json and not sample.bms.raw_status_valid
            assert not sample.bms.cell_voltages and math.isnan(sample.bms.current) and math.isnan(sample.bms.voltage)

        session = status[-1].session_id
        tick = 0
        angular = 0.0
        enable_blade = release == "v1.5.0"
        blade_request_id = 1 if enable_blade else 0

        def send_command():
            """Publish the next drive sample for the active session and blade request."""
            nonlocal tick
            tick += 1
            request = ActuatorCommand(session_id=session, sequence=tick, enable_drive=True,
                                      enable_blade=enable_blade, blade_request_id=blade_request_id)
            request.header.stamp = node.get_clock().now().to_msg()
            request.twist.linear.x = 0.125
            request.twist.angular.z = angular
            command.publish(request)

        def observed_duty():
            """Read the blade duty commands received by the firmware fixture."""
            return [record for record in fixture_log.read_text().splitlines() if record.startswith("Mower duty ")]

        assert observed_duty() == []
        timer = node.create_timer(0.06, send_command)
        try:
            await_wire(lambda: twists and twists[-1].twist.linear.x == 0.125 and twists[-1].twist.angular.z == 0.0)
            for angular in (0.25, -0.25):
                expected_yaw = math.copysign((0.3 - 0.1) / TRACK_METERS, angular)
                await_wire(lambda: twists[-1].twist.linear.x == 0.2 and
                           math.isclose(twists[-1].twist.angular.z, expected_yaw, rel_tol=1e-12))
            if release == "v1.5.0":
                await_wire(lambda: "Mower duty 0.4" in observed_duty() and
                           status[-1].session_id == session and status[-1].blade_request_id == blade_request_id and
                           status[-1].blade_request_state == HardwareStatus.BLADE_POWER_SENT and
                           status[-1].blade_rpm_after_power and status[-1].blade_feedback_valid and
                           status[-1].blade_rpm == 2400.0)
                assert "Nonzero drive command" in fixture_log.read_text().splitlines()

                # Omit only the RPM field, keeping ESC status and drive feedback live.
                rpm_missing.touch()
                await_wire(lambda: observed_duty()[-1] == "Mower duty 0" and
                           status[-1].session_id == session and status[-1].drive_ready and
                           not status[-1].blade_feedback_valid and math.isnan(status[-1].blade_rpm) and
                           telemetry[-1].mower_esc.status_valid and math.isnan(telemetry[-1].mower_esc.rpm))
                without_rpm = len(status) - 1
                blade_request_id = 2
                angular = 0.0
                # A changed wheel response proves the missing-RPM arm permits reached the writer.
                await_wire(lambda: twists[-1].twist.linear.x == 0.125 and twists[-1].twist.angular.z == 0.0)

                enable_blade = False
                blade_request_id = 3
                angular = 0.25
                await_wire(lambda: twists[-1].twist.linear.x == 0.2 and twists[-1].twist.angular.z > 0.0)
                assert all(not row.blade_feedback_valid and math.isnan(row.blade_rpm) and
                           row.blade_request_id == 0 and row.blade_request_state == HardwareStatus.BLADE_REQUEST_NONE and
                           not row.blade_rpm_after_power
                           for row in status[without_rpm:])
                rpm_missing.unlink()
                await_wire(lambda: status[-1].session_id == session and
                           status[-1].blade_request_id == blade_request_id and
                           status[-1].blade_request_state == HardwareStatus.BLADE_REST_CONFIRMED and
                           status[-1].blade_feedback_valid and status[-1].blade_rpm == 0.0, seconds=20)
                assert observed_duty() == ["Mower duty 0.4", "Mower duty 0"], fixture_log
                print(f"{release}: verified attributed blade power and rest, and inhibited power without RPM",
                      flush=True)
        finally:
            node.destroy_timer(timer)
        malformed.touch()
        await_wire(lambda: not status[-1].drive_ready and not status[-1].blade_feedback_valid and
                   not telemetry[-1].left_esc.status_valid and not telemetry[-1].mower_esc.status_valid and
                   twists[-1].twist.linear.x == 0.0)
        assert status[-1].online and status[-1].session_id != session and telemetry[-1].right_esc.status_valid
        assert math.isnan(telemetry[-1].left_esc.temperature_pcb) and math.isnan(telemetry[-1].mower_esc.rpm)
        malformed.unlink()
        await_wire(lambda: status[-1].drive_ready and status[-1].blade_feedback_valid)
        assert twists[-1].twist.linear.x == 0.0
        voltage_missing.touch()
        await_wire(lambda: telemetry[-1].charger.status == "Comms Error" and
                   math.isnan(telemetry[-1].charger.battery_voltage_adc))
        if release == "v1.5.0":
            assert status[-1].online and status[-1].drive_ready and telemetry[-1].bms.available
        else:
            assert not status[-1].online and not status[-1].drive_ready and not telemetry[-1].bms.available
        print(f"{release}: verified calibrated turns in both directions and malformed ESC handling", flush=True)


def main():
    """Exercise supported releases and verify that unknown versions inhibit motion."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--v14", required=True, type=Path)
    parser.add_argument("--v15", required=True, type=Path)
    parser.add_argument("--comms", required=True, type=Path)
    parser.add_argument("--artifacts", required=True, type=Path)
    options = parser.parse_args()
    options.artifacts.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    try:
        for release in ("v1.4.0", "v1.4.1", "v1.4.2", "v1.4.3", "v1.5.0"):
            run(options.v15 if release == "v1.5.0" else options.v14, options.comms, release, options.artifacts)
        run(options.v14, options.comms, "v1.4.0", options.artifacts, major=False)
        run(options.v14, options.comms, "v1.4.4", options.artifacts, supported=False)
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
