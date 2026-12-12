"""Load an editor round-trip and compare the guarded mission and YASMIN viewer states."""

import argparse
from contextlib import contextmanager
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
from xml.etree import ElementTree

from openmower_interfaces.msg import ActuatorCommand, HardwareStatus, MissionState
from openmower_interfaces.srv import MissionCommand
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from yasmin_editor.io.xml_converter import model_from_xml, model_to_xml
from yasmin_msgs.msg import StateMachine

from mission_ros_test import Fixture, until


class Observer(Node):
    """Compare the mission snapshot with the state shown in the YASMIN viewer."""

    def __init__(self):
        """Observe the mission snapshot and viewer graph with simulated hardware."""
        super().__init__("mission_editor_test")
        self.emergency = False
        self.snapshot = None
        self.viewer = None
        self.permits = []
        self.hardware = self.create_publisher(HardwareStatus, "hardware/status", qos_profile_sensor_data)
        self.create_subscription(MissionState, "mission/state", self.on_snapshot,
                                 QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(ActuatorCommand, "hardware/command", self.permits.append, 10)
        self.create_subscription(StateMachine, "/fsm_viewer", self.on_viewer, 10)
        self.commands = self.create_client(MissionCommand, "mission/command")
        self.create_timer(0.04, self.publish_hardware)

    def publish_hardware(self):
        """Publish a fresh board status for the current editor scenario."""
        message = HardwareStatus(session_id="editor-fixture", online=True, emergency_known=True, drive_ready=True, blade_power_available=True,
                                 emergency_active=self.emergency, emergency_latched=self.emergency,
                                 emergency_reason="editor fixture")
        message.header.stamp = self.get_clock().now().to_msg()
        self.hardware.publish(message)

    def on_snapshot(self, snapshot):
        """Cache the latest mission state for comparison with the viewer."""
        self.snapshot = snapshot

    def on_viewer(self, viewer):
        """Keep the latest YASMIN state hierarchy."""
        self.viewer = viewer

    def until(self, condition, description, timeout=8):
        """Spin until the requested state appears or the check times out."""
        limit = time.monotonic() + timeout
        while time.monotonic() < limit:
            rclpy.spin_once(self, timeout_sec=0.05)
            if condition():
                return
        raise AssertionError(f"Timed out waiting for {description}. Mission={self.snapshot}, viewer={self.viewer}")

    def viewer_active(self, state_name):
        """Match the root machine's current child to its displayed state name."""
        if not self.viewer or not self.viewer.states:
            return False
        root = self.viewer.states[0]
        return any(state.id == root.current_state and state.name == state_name for state in self.viewer.states)


def args_for(executable, chart, checkpoint):
    """Select the edited chart and an isolated job checkpoint."""
    return [executable, "--ros-args", "-p", f"chart_path:={chart}", "-p", f"checkpoint_path:={checkpoint}"]


def run_valid(executable, chart, directory):
    """Check that the mission and viewer agree on the edited state."""
    rclpy.init()
    fixture = Observer()
    proc = subprocess.Popen(args_for(executable, chart, directory / "demo.checkpoint"))
    try:
        fixture.until(lambda: fixture.snapshot and fixture.snapshot.state == "InspectIdle", "passive ROS state")
        assert fixture.snapshot.allowed_commands == ["Pause"]
        fixture.until(lambda: fixture.viewer_active("InspectIdle"), "passive state in the YASMIN viewer")
        root = fixture.viewer.states[0]
        assert root.name == "OpenMowerMission_v2", root
        ready = next(state for state in fixture.viewer.states if state.name == "Ready")
        assert any(edge.outcome == "idle_entered" and edge.state == "InspectIdle" for edge in ready.transitions)
        fixture.until(lambda: fixture.snapshot.state == "Ready", "plug-in outcome returning to Ready")
        fixture.until(lambda: fixture.viewer_active("Ready"), "Ready in the YASMIN viewer")
        assert fixture.permits
        assert not any(command.enable_drive or command.enable_blade for command in fixture.permits)
    finally:
        proc.terminate()
        proc.wait(timeout=5)
        fixture.destroy_node()
        rclpy.shutdown()
    assert proc.returncode == 0


def run_interrupted(executable, chart, directory):
    """Check command rejection and emergency handling during a passive state."""
    rclpy.init()
    fixture = Observer()
    proc = subprocess.Popen(args_for(executable, chart, directory / "trip.checkpoint"))
    try:
        fixture.until(lambda: fixture.snapshot and fixture.snapshot.state == "InspectIdle", "passive ROS state")
        denied = fixture.commands.call_async(MissionCommand.Request(request_id="start-during-plugin", command="StartMowing"))
        fixture.until(denied.done, "guarded command rejection")
        assert not denied.result().accepted and denied.result().reason_code == "PASSIVE_STATE_ACTIVE", denied.result()

        fixture.emergency = True
        fixture.until(lambda: fixture.snapshot.state == "Emergency", "immediately latched emergency")
        assert fixture.snapshot.reason_code == "HARDWARE_EMERGENCY"
        fixture.until(lambda: fixture.viewer_active("Emergency"), "interrupted plug-in leaving the active chart")
        assert fixture.permits
        assert not any(command.enable_drive or command.enable_blade for command in fixture.permits)
    finally:
        proc.terminate()
        proc.wait(timeout=5)
        fixture.destroy_node()
        rclpy.shutdown()
    assert proc.returncode == 0


@contextmanager
def plant_mission(executable, chart, path, *settings):
    """Run the edited chart with a live plant and clean up its ROS resources."""
    rclpy.init()
    fixture = Fixture()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(fixture)
    worker = threading.Thread(target=executor.spin)
    firmware = threading.Thread(target=fixture.run_plant)
    worker.start()
    firmware.start()
    process = subprocess.Popen(args_for(executable, chart, path) +
                               ["-p", "enable_mower:=true", "-p", "dock_settle_seconds:=0.20", *settings])
    try:
        until(fixture.command_client.service_is_ready, "guarded-return command service")
        fixture.await_state(lambda value: value.state == "Emergency", "initial trip")
        fixture.emergency_active = False
        fixture.navigation_active = True
        fixture.await_state(lambda value: "AcknowledgeEmergency" in value.allowed_commands, "cause clear")
        assert fixture.send("AcknowledgeEmergency", "initial-ack").accepted
        fixture.await_state(lambda value: value.state == "Docked" and "StartMowing" in value.allowed_commands,
                            "job authorized by fresh prerequisites")
        yield fixture
    finally:
        if process.poll() is None:
            process.terminate()
            process.wait(timeout=5)
        fixture.finish_plant.set()
        firmware.join(timeout=3)
        executor.shutdown()
        worker.join(timeout=5)
        fixture.destroy_node()
        rclpy.shutdown()
    assert process.returncode == 0


def output_counts(fixture):
    """Snapshot drive and blade permit counts before a guarded transition."""
    return fixture.enabled_drive_count, fixture.enabled_blade_count


def assert_held(fixture, counts):
    """Detect even a brief enable command while the mission must remain stopped."""
    for _ in range(35):
        fixture.velocity(0.35)
        time.sleep(0.02)
    assert output_counts(fixture) == counts, fixture.state
    assert not fixture.output.enable_drive and not fixture.output.enable_blade


def acknowledge_replacement(fixture, name, counts):
    """Require an explicit acknowledgement before accepting a new dock command."""
    rejected = fixture.send("Dock", f"{name}-before-ack")
    assert not rejected.accepted and rejected.reason_code == "EMERGENCY_ACKNOWLEDGEMENT_REQUIRED", rejected
    fixture.await_state(lambda value: "AcknowledgeEmergency" in value.allowed_commands, "fresh replacement evidence")
    assert fixture.send("AcknowledgeEmergency", f"{name}-ack").accepted
    fixture.await_state(lambda value: value.state in ("Ready", "Docked"), "acknowledged without permission")
    assert_held(fixture, counts)


def run_guarded_return(executable, chart, directory):
    """Exercise the edited return path with active motion guards."""
    with plant_mission(executable, chart, directory / "return.checkpoint") as fixture:
        assert fixture.send("StartMowing", "return-job").accepted
        fixture.await_state(lambda value: value.state == "InspectIdle" and not fixture.output.enable_drive,
                            "authorized return passing through plug-in")
        assert not fixture.output.enable_blade
        fixture.await_state(lambda value: value.state == "Docked" and value.reason_code == "DOCK_CHARGING_CONFIRMED",
                            "plug-in continuing through the guarded return")

        assert fixture.send("StartMowing", "invalidated-return-job").accepted
        fixture.await_state(lambda value: value.state == "InspectIdle" and not fixture.output.enable_drive,
                            "second authorized return entering plug-in")
        fixture.navigation_active = False
        counts = output_counts(fixture)
        fixture.await_state(lambda value: value.state == "Paused", "continuation blocked after navigation readiness loss")
        until(lambda: any(event.reason_code == "PASSIVE_STATE_GUARD_REJECTED" for event in fixture.events),
              "passive readiness rejection")
        assert not fixture.output.enable_drive and not fixture.output.enable_blade
        assert output_counts(fixture) == counts

        fixture.navigation_active = True
        fixture.await_state(lambda value: "StartMowing" in value.allowed_commands, "fresh navigation prerequisites")
        assert fixture.send("StartMowing", "passive-replacement-job").accepted
        fixture.await_state(lambda value: value.state == "InspectIdle" and not fixture.output.enable_drive,
                            "third authorized return entering plug-in")
        counts = output_counts(fixture)
        fixture.hardware_link = ("replacement-passive", True)
        fixture.await_state(lambda value: value.state == "Emergency" and value.reason_code == "HARDWARE_SESSION_CHANGED",
                            "passive return rejected on a healthy replacement link")
        assert_held(fixture, counts)
        acknowledge_replacement(fixture, "passive", counts)
        fixture.await_state(lambda value: "Dock" in value.allowed_commands, "guarded returns available")
        assert fixture.send("Dock", "separate-return-after-passive").accepted
        fixture.await_state(lambda value: value.state == "Docked" and value.reason_code == "DOCK_CHARGING_CONFIRMED",
                            "new operator-authorized return")
        assert fixture.enabled_drive_count > counts[0] and fixture.enabled_blade_count == counts[1]


def run_automatic_replacement(executable, chart, directory):
    """Check the automatic return path across a hardware session change."""
    with plant_mission(executable, chart, directory / "automatic.checkpoint",
                       "-p", "mode:=auto", "-p", "charge_ready_seconds:=0.30") as fixture:
        fixture.battery_full = False
        assert fixture.send("StartMowing", "arm-automatic-job").accepted
        fixture.await_state(lambda value: value.state == "Docked" and value.reason_code == "DOCK_CHARGING_CONFIRMED",
                            "automatic job returned and is waiting to recharge")
        counts = output_counts(fixture)
        fixture.hardware_link = ("replacement-auto", True)
        fixture.await_state(lambda value: value.state == "Emergency" and value.reason_code == "HARDWARE_SESSION_CHANGED",
                            "armed automatic departure rejected on a replacement link")
        fixture.battery_full = True
        acknowledge_replacement(fixture, "automatic", counts)


def run_redock_replacement(executable, chart, directory):
    """Check redocking when hardware status changes or expires."""
    with plant_mission(executable, chart, directory / "redock.checkpoint",
                       "-p", "docking_redock:=true") as fixture:
        assert fixture.send("Dock", "qualify-redock").accepted
        fixture.await_state(lambda value: value.state == "Docked" and value.reason_code == "DOCK_CHARGING_CONFIRMED",
                            "qualified dock and armed redock")
        counts = output_counts(fixture)
        fixture.hardware_link = ("replacement-redock", False)
        fixture.await_state(lambda value: value.state == "Emergency" and value.reason_code == "HARDWARE_SESSION_CHANGED",
                            "armed redock rejected on an unqualified replacement link")
        failed = fixture.send("AcknowledgeEmergency", "redock-unqualified")
        assert not failed.accepted and failed.reason_code == "HARDWARE_STATUS_STALE", failed
        fixture.dock_contact_override = False
        fixture.hardware_link = ("replacement-redock", True)
        acknowledge_replacement(fixture, "redock", counts)


def run_redock_with_retained_job(executable, chart, directory):
    """Verify that redocking preserves the pending mowing job."""
    with plant_mission(executable, chart, directory / "redock-retained-job.checkpoint",
                       "-p", "docking_redock:=true", "-p", "mode:=manual") as fixture:
        assert fixture.send("StartMowing", "start-redock-job").accepted
        cutting = fixture.await_state(lambda value: value.state == "Cutting", "mowing before redock")
        assert cutting.job_id and cutting.outing_job_id == cutting.job_id and cutting.outing_sequence > 0
        assert fixture.send("Pause", "pause-redock-job").accepted
        fixture.await_state(lambda value: value.state == "Paused" and "Dock" in value.allowed_commands,
                            "paused job with the return guard available")
        assert fixture.send("Dock", "return-redock-job").accepted
        docked = fixture.await_state(
            lambda value: value.state == "Docked" and value.reason_code == "DOCK_CHARGING_CONFIRMED",
            "qualified charging contact with an unfinished job",
        )
        assert docked.job_id == cutting.job_id
        assert docked.outing_sequence == 0 and not docked.outing_job_id

        blade_permits = fixture.enabled_blade_count
        fixture.dock_contact_override = False
        redock = fixture.await_state(
            lambda value: value.state == "Undocking" and value.reason_code == "REDOCK_AUTHORIZED",
            "contact loss qualified for automatic redock",
        )
        assert redock.job_id == cutting.job_id
        assert redock.outing_sequence == 0 and not redock.outing_job_id, redock
        until(lambda: fixture.x < fixture.dock - 0.06, "measured reverse movement during redock")
        fixture.dock_contact_override = None
        settled = fixture.await_state(
            lambda value: value.state == "Docked" and value.reason_code == "DOCK_CHARGING_CONFIRMED"
            and value.revision > redock.revision,
            "automatic redock restored qualified charging contact",
        )
        until(lambda: any(event.revision == settled.revision for event in fixture.events), "redock transition history")
        redock_events = [event for event in fixture.events if redock.revision <= event.revision <= settled.revision]
        assert {event.state for event in redock_events} >= {"Undocking", "Acquire", "DockTransit", "Docked"}
        assert all(event.job_id == cutting.job_id and event.outing_sequence == 0 and not event.outing_job_id
                   for event in redock_events)
        assert fixture.enabled_blade_count == blade_permits

        fixture.await_state(lambda value: "StartMowing" in value.allowed_commands, "qualified mowing departure")
        assert fixture.send("StartMowing", "resume-after-redock").accepted
        departure = fixture.await_state(lambda value: value.state == "Undocking" and value.revision > settled.revision,
                                       "authorized departure after redock")
        assert departure.outing_sequence > cutting.outing_sequence
        assert departure.job_id == departure.outing_job_id == cutting.job_id
        until(lambda: fixture.x < fixture.dock - 0.06, "measured movement on the new mowing outing")


def main():
    """Run the edited chart through viewer, interruption and return checks."""
    parser = argparse.ArgumentParser()
    parser.add_argument("executable", type=Path)
    parser.add_argument("chart", type=Path)
    parser.add_argument("example", type=Path)
    cli = parser.parse_args()
    with tempfile.TemporaryDirectory() as work:
        directory = Path(work)
        example = directory / "example.xml"
        subprocess.run([sys.executable, cli.example, cli.chart, example], check=True)
        edited = directory / "roundtrip.xml"
        model_to_xml(model_from_xml(example), edited)

        for source, signal, destination in (
            ("InspectIdle", "inspection_finished", "Cutting"),
            ("Emergency", "emergency_acknowledged", "Planning"),
            ("DockApproach", "dock_contact", "Docked"),
        ):
            chart = ElementTree.parse(edited)
            edge = chart.find(f"./State[@name='{source}']/Transition[@from='{signal}']")
            assert edge is not None, (source, signal)
            edge.set("to", destination)
            unsafe = directory / "unsafe.xml"
            chart.write(unsafe)
            rejected = subprocess.run(args_for(cli.executable, unsafe, directory / "unsafe.checkpoint"),
                                      capture_output=True, text=True, timeout=5)
            assert rejected.returncode != 0 and "Unsafe" in rejected.stderr, rejected.stderr
        rejected = subprocess.run(args_for(cli.executable, edited, directory / "unapproved.checkpoint") +
                                  ["-p", "passive_plugins:=['external/OtherPlugin']"],
                                  capture_output=True, text=True, timeout=5)
        assert rejected.returncode != 0 and "Unapproved passive plug-in" in rejected.stderr, rejected.stderr
        run_valid(cli.executable, edited, directory)
        run_interrupted(cli.executable, edited, directory)

        composed = ElementTree.parse(edited)
        ready = composed.find("./State[@name='Ready']")
        idle_entry = ready.find("Transition[@from='idle_entered']")
        previous_return = composed.find("./State[@name='Cutting']/Transition[@from='job_finished_return']")
        passive_exit = composed.find("./State[@name='InspectIdle']/Transition[@from='inspection_finished']")
        previous_return.set("to", "InspectIdle")
        passive_exit.set("to", "DockTransit")
        invalid_shared_route = directory / "unsafe_shared_scope.xml"
        composed.write(invalid_shared_route)
        rejected = subprocess.run(args_for(cli.executable, invalid_shared_route, directory / "unsafe.checkpoint"),
                                  capture_output=True, text=True, timeout=5)
        assert rejected.returncode != 0 and "Unsafe passive exit" in rejected.stderr, rejected.stderr
        ready.remove(idle_entry)
        authorized = directory / "guarded_return.xml"
        composed.write(authorized)
        run_guarded_return(cli.executable, authorized, directory)
        run_automatic_replacement(cli.executable, cli.chart, directory)
        run_redock_replacement(cli.executable, cli.chart, directory)
        run_redock_with_retained_job(cli.executable, cli.chart, directory)


if __name__ == "__main__":
    main()
