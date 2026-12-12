"""Exercise bounded field recovery, runtime controls, and map recording."""

from contextlib import contextmanager
from copy import deepcopy
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
from xml.etree import ElementTree

from geometry_msgs.msg import TwistStamped
from nav2_msgs.action import BackUp, DriveOnHeading, FollowPath, NavigateToPose
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParametersAtomically
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
import rclpy

from mission_ros_test import Fixture, stop, until


class ParityFixture(Fixture):
    """Exercise approach recovery and recording against configurable navigation outcomes."""

    def __init__(self):
        """Add recovery action servers and record navigation attempts."""
        super().__init__()
        self.x = 0.55
        self.position_variance = 1.0004
        self.blade_reversible = True
        self.blade_directions = []
        self.contact_x = None
        self.final_ingress_x = None
        self.emergency_active = False
        self.emergency_latched = False
        self.navigation_active = True
        self.navigate_goals = []
        self.backup_goals = []
        self.forward_goals = []
        self.set_parameters = self.create_client(SetParametersAtomically, "openmower_mission/set_parameters_atomically")
        self.recovery_pub = self.create_publisher(TwistStamped, "cmd_vel_recovery", qos_profile_sensor_data)
        group = ReentrantCallbackGroup()
        for kind, name, execute in ((BackUp, "backup", self.backup),
                                    (DriveOnHeading, "drive_on_heading", self.forward)):
            self.servers.append(ActionServer(self, kind, name, execute, callback_group=group,
                                             cancel_callback=self.cancel_goal))

    def receive(self, message):
        """Track blade use across recovery and manual control."""
        super().receive(message)
        if message.enable_blade:
            self.blade_directions.append(message.reverse_blade)

    def plant(self):
        """Apply dock contact for the selected phase of the approach."""
        if self.state.state == "DockApproach" and self.dock_contact_override is None and self.x >= self.dock - 0.025:
            self.contact_x = self.x
            self.dock_contact_override = True
        super().plant()

    def follow(self, goal):
        """Simulate dock path outcomes independently of ordinary path following."""
        if goal.request.controller_id != "DockPath":
            return super().follow(goal)
        deadline = time.monotonic() + 8
        target = goal.request.path.poses[-1].pose.position.x
        while self.x < target and time.monotonic() < deadline and not goal.is_cancel_requested:
            self.velocity(0.10)
            time.sleep(0.025)
        self.final_ingress_x = self.x
        if goal.is_cancel_requested:
            goal.canceled()
        elif self.x >= target:
            goal.succeed()
        else:
            goal.abort()
        return FollowPath.Result()

    def navigate(self, goal):
        """Record each target and exercise recovery on the first attempt."""
        self.navigate_goals.append(goal.request.pose.pose.position.x)
        if len(self.navigate_goals) == 1:
            goal.abort()
            return NavigateToPose.Result(error_msg="approach blocked")
        return super().navigate(goal)

    def backup(self, goal):
        """Return a collision result for the requested reverse maneuver."""
        self.backup_goals.append(goal.request)
        goal.abort()
        return BackUp.Result(error_code=BackUp.Result.COLLISION_AHEAD, error_msg="obstacle behind")

    def forward(self, goal):
        """Record the forward recovery request and return the test outcome."""
        self.forward_goals.append(goal.request)
        start = self.x
        deadline = time.monotonic() + 4
        while self.x - start < 0.16 and time.monotonic() < deadline:
            assert not self.output.enable_blade
            self.velocity(-0.4)  # Wrong velocity source for the live recovery action.
            cmd = TwistStamped()
            cmd.header.stamp = self.get_clock().now().to_msg()
            cmd.header.frame_id = "base_link"
            cmd.twist.linear.x = goal.request.speed
            self.recovery_pub.publish(cmd)
            time.sleep(0.03)
        if self.x - start >= 0.16:
            goal.succeed()
            return DriveOnHeading.Result()
        goal.abort()
        return DriveOnHeading.Result(error_msg="recovery drive timed out")

    def pause_setting(self, enabled):
        """Apply the manual mowing hold through the live parameter service."""
        future = self.set_parameters.call_async(SetParametersAtomically.Request(parameters=[
            Parameter(name="manual_pause_mowing", value=ParameterValue(
                type=ParameterType.PARAMETER_BOOL, bool_value=enabled)),
        ]))
        until(future.done, "manual mowing hold setting")
        assert future.result().result.successful, future.result()


@contextmanager
def mission(executable, chart, path, *settings, env=None):
    """Start the mission with a private checkpoint and stop it on exit."""
    args = [executable, "--ros-args", "-p", f"chart_path:={chart}", "-p", f"checkpoint_path:={path}",
            "-p", "publish_yasmin_viewer:=false", "-p", "enable_mower:=true", "-p", "dock_settle_seconds:=0.20",
            "-p", "gps_timeout:=3.0", "-p", "docking_extra_time:=0.5",
            "-p", "randomize_mow_motor_direction:=true"]
    for setting in settings:
        args.extend(("-p", setting))
    process = subprocess.Popen(args, env=env)
    try:
        yield process
    finally:
        if process.poll() is None:
            stop(process)


def recovery(fixture):
    """Check bounded recovery and the job state after an unsuccessful attempt."""
    fixture.await_state(lambda value: value.state == "Ready" and "StartMowing" in value.allowed_commands,
                        "authorized fixture start")
    assert fixture.send("StartMowing", "recovery-start").accepted
    cutting = fixture.await_state(lambda value: value.state == "Cutting" and value.confirmed_index > 0,
                                  "confirmed sample after bounded recovery")
    assert cutting.current_area == 0
    assert fixture.navigate_goals[:2] == [fixture.samples[0]] * 2
    assert len(fixture.backup_goals) == len(fixture.forward_goals) == 1
    assert not fixture.backup_goals[0].disable_collision_checks
    assert not fixture.forward_goals[0].disable_collision_checks
    assert fixture.backup_goals[0].target.x < 0 < fixture.forward_goals[0].target.x
    assert {"APPROACH_RECOVERY", "RECOVERY_FORWARD_ATTEMPT", "RECOVERY_APPROACH_RETRY"} <= {
        event.reason_code for event in fixture.events}
    assert fixture.cut_starts == [fixture.samples[0]]

    fixture.position_accuracy = 0.60
    held = fixture.await_state(lambda value: value.reason_code == "LOCALIZATION_HOLD"
                              and value.substate == "WaitingForQualifiedFix", "stopped after cancelled cutting")
    assert held.confirmed_index >= cutting.confirmed_index
    assert not fixture.output.enable_drive and not fixture.output.enable_blade
    assert not any(event.reason_code == "JOB_VERIFIED_COMPLETE" for event in fixture.events)
    fixture.position_accuracy = 0.02
    fixture.await_state(lambda value: value.state == "Cutting" and len(fixture.cut_starts) == 2,
                        "cut resumed after qualified pose")
    assert fixture.cut_starts[1] == fixture.samples[held.confirmed_index]
    assert len(set(fixture.blade_directions)) == 1, "an interrupted job keeps its authorized blade direction"

    fixture.pause_setting(True)
    stopped = fixture.await_state(lambda value: value.reason_code == "MANUAL_MOWING_HOLD", "live manual hold")
    assert stopped.job_id == cutting.job_id and stopped.confirmed_index >= held.confirmed_index
    assert not fixture.output.enable_blade
    fixture.await_state(lambda value: value.state == "Docked"
                        and "StartMowing=MANUAL_MOWING_HOLD" in value.command_rejections,
                        "job preserved and hold blocks a new start after docking")
    assert fixture.contact_x is not None and 0.02 <= fixture.final_ingress_x - fixture.contact_x <= 0.075
    fixture.pause_setting(False)
    fixture.await_state(lambda value: "Resume" in value.allowed_commands, "hold cleared and job can resume")


def native_recording_modes(fixture):
    """Verify supported recording modes and reject unknown mode names."""
    for mode in ("legacy", "unknown"):
        assert not fixture.send("StartRecording", f"reject-recording-{mode}", mode).accepted
    assert fixture.send("StartRecording", "default-recording").accepted
    opened = fixture.await_state(lambda value: value.state == "Recording", "default recording ready")
    assert opened.recording_automatic and not opened.recording_collecting
    assert fixture.send("ToggleRecording", "gamepad-polygon").accepted
    assert fixture.send("ToggleAutomaticCollection", "gamepad-manual-points").accepted
    assert fixture.send("SampleRecording", "gamepad-sample", "gamepad").accepted
    assert fixture.send("DiscardRecordingDraft", "gamepad-discard-draft").accepted

    for mode in ("legacy", "unknown"):
        assert not fixture.send("RecordDock", f"reject-dock-{mode}", mode).accepted
    assert fixture.send("RecordDock", "dock-approach", "sample").accepted
    fixture.await_state(lambda value: value.reason_code == "DOCK_APPROACH_RECORDED", "dock approach sampled")
    assert fixture.saved_map is None
    assert fixture.send("DiscardRecording", "close-default-recording").accepted

    assert fixture.send("StartRecording", "manual-recording", "manual").accepted
    opened = fixture.await_state(lambda value: value.reason_code == "RECORDING_STARTED", "manual recording ready")
    assert opened.recording_collecting and not opened.recording_automatic
    assert fixture.send("FinishPolygon", "finish-empty-manual-polygon").accepted
    fixture.await_state(lambda value: not value.recording_collecting, "manual collection stopped")
    for command, polygon_type, offset in (("RecordNavigationArea", "nav", 0.0), ("RecordHole", "obstacle", 0.3)):
        assert fixture.send(command, f"open-{polygon_type}").accepted
        opened = fixture.await_state(lambda value: value.substate == polygon_type and value.recording_collecting,
                                    f"{polygon_type} collection started")
        assert not opened.recording_automatic
        for index, (x, y) in enumerate(((0.2, 0.2), (1.0, 0.2), (1.0, 1.0), (0.2, 1.0))):
            fixture.x, fixture.y = x + offset, y + offset
            time.sleep(0.09)
            assert fixture.send("SampleRecording", f"{polygon_type}-{index}").accepted
        assert fixture.send("FinishPolygon", f"finish-{polygon_type}").accepted
        fixture.await_state(lambda value: not value.recording_collecting, f"{polygon_type} collection stopped")
    fixture.await_state(lambda value: "SaveRecording" in value.allowed_commands, "completed navigation and hole")
    assert fixture.send("DiscardRecording", "close-manual-recording").accepted


def recording(fixture):
    """Check manual control and map operations within a recording session."""
    assert fixture.send("StartRecording", "record-mode", "paused").accepted
    entered = fixture.await_state(lambda value: value.state == "Recording", "paused recording ready")
    assert entered.recording_automatic and not entered.recording_collecting
    assert not fixture.send("SampleRecording", "inactive-sample").accepted
    assert not fixture.send("SaveRecording", "empty-save", "mow_keep").accepted
    assert fixture.send("BeginPolygon", "short-polygon").accepted
    assert fixture.send("FinishPolygon", "finish-short-polygon").accepted
    fixture.await_state(lambda value: value.reason_code == "RECORDING_POLYGON_TOO_SHORT"
                        and not value.recording_collecting, "short polygon stops without a map change")
    assert fixture.saved_map is None
    assert fixture.send("BeginPolygon", "begin-polygon").accepted
    assert not fixture.send("SampleRecording", "auto-sample-rejected").accepted
    assert fixture.send("DisableAutomaticCollection", "manual-points").accepted
    for index, (x, y) in enumerate(((0.2, 0.2), (1.0, 0.2), (1.0, 1.0), (0.2, 1.0))):
        fixture.x, fixture.y = x, y
        time.sleep(0.09)
        assert fixture.send("SampleRecording", f"sample-{index}").accepted
    assert fixture.send("FinishPolygon", "finish-polygon").accepted
    fixture.await_state(lambda value: not value.recording_collecting, "finish closes only the polygon")
    assert fixture.saved_map is None
    assert fixture.send("SaveRecording", "save-polygon", "navigation_keep").accepted
    saved = fixture.await_state(lambda value: value.reason_code == "RECORDING_SAVED", "explicit map save")
    assert saved.state == "Recording" and not saved.recording_collecting
    assert json.loads(fixture.saved_map[1])["areas"][-1]["properties"]["type"] == "nav"

    before = len(fixture.blade_directions)
    fixture.dock_contact_override = False
    fixture.manual_request = 0.0
    time.sleep(0.12)
    fixture.manual_request = 0.12
    fixture.start_manual_mowing("recording-manual-blade")
    until(lambda: fixture.state.substate == "ManualMowing" and len(fixture.blade_directions) > before,
          "confirmed manual blade with separately authorized reverse direction")
    assert fixture.blade_directions[-1] != fixture.blade_directions[0]
    assert fixture.send("StopManualMowing", "recording-stop-blade").accepted
    fixture.manual_request = 0.0

    assert fixture.send("BeginPolygon", "second-draft").accepted
    assert fixture.send("EnableAutomaticCollection", "automatic-points").accepted
    assert fixture.send("DiscardRecordingDraft", "discard-draft").accepted
    discarded = fixture.await_state(lambda value: value.reason_code == "RECORDING_DRAFT_DISCARDED", "draft discarded")
    assert discarded.state == "Recording" and not discarded.recording_collecting
    assert fixture.send("DiscardRecording", "exit-mode").accepted


def unrelated_checkpoint_files(fixture, executable, chart, directory):
    """Verify how startup handles files outside the active job record."""
    fixture.x, fixture.y = 0.55, 0.0
    fixture.dock_contact_override = None
    path = directory / "new-mission"
    path.with_suffix(".legacy.json").write_text("{}")
    (directory / "checkpoint.bag").write_bytes(b"#ROSBAG V2.0\n")
    prior = fixture.state.session_id
    with mission(executable, chart, path):
        state = fixture.await_state(lambda value: value.session_id != prior and value.state == "Ready",
                                    "ready with no native checkpoint")
        assert not state.job_id and state.angle_offset_radians == 0.0


def composed_chart(source, path):
    """Prepare an edited XML graph for the composition checks."""
    document = ElementTree.parse(source)
    root = document.getroot()
    transit = root.find("./State[@name='Transit']")
    first_approach = deepcopy(transit)
    first_approach.set("name", "ApproachFirstSample")
    first_approach.set("behavior", "Transit")
    root.append(first_approach)
    root.find("./State[@name='Planning']/Transition[@from='plan_validated']").set("to", "ApproachFirstSample")
    document.write(path, encoding="utf-8")
    return document


def rejects_unauthorized_composition(executable, chart, directory):
    """Require startup to reject unsafe or duplicate graph composition."""
    path = directory / "unsafe-graph.xml"
    document = composed_chart(chart, path)
    alias = document.getroot().find("./State[@name='ApproachFirstSample']")
    alias.set("behavior", "SpinUp")
    document.write(path, encoding="utf-8")
    result = subprocess.run([executable, "--ros-args", "-p", f"chart_path:={path}", "-p",
                             f"checkpoint_path:={directory / 'unsafe-checkpoint'}"],
                            capture_output=True, text=True, timeout=5)
    assert result.returncode != 0 and "Unsafe or duplicate transition" in result.stderr, result.stderr


def main():
    """Exercise recovery, recording and graph validation with the installed mission."""
    executable, chart = map(Path, sys.argv[1:])
    rclpy.init()
    fixture = ParityFixture()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(fixture)
    worker = threading.Thread(target=executor.spin)
    firmware = threading.Thread(target=fixture.run_plant)
    worker.start()
    firmware.start()
    try:
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary)
            rejects_unauthorized_composition(executable, chart, directory)
            composed = directory / "composed.xml"
            composed_chart(chart, composed)
            with mission(executable, composed, directory / "parity"):
                recovery(fixture)
                native_recording_modes(fixture)
                recording(fixture)
            unrelated_checkpoint_files(fixture, executable, chart, directory)
    finally:
        fixture.finish_plant.set()
        firmware.join(timeout=3)
        executor.shutdown()
        worker.join(timeout=5)
        fixture.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
