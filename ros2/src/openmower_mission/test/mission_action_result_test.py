"""Reconcile a finished action when its original result response is missing."""

from pathlib import Path
import shlex
import sys
import tempfile
import threading
import time

from action_msgs.msg import GoalStatus
from nav2_msgs.action import FollowPath
import rclpy
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from mission_parity_test import mission
from mission_ros_test import Fixture, until


class ResultFaultServer(ActionServer):
    def __init__(self, fixture, reply_to_retry):
        self.reply_to_retry = reply_to_retry
        self.requests = []
        self.original_request = None
        self.original_id = None
        super().__init__(fixture, FollowPath, "follow_path", fixture.follow, callback_group=ReentrantCallbackGroup())

    async def _execute_get_result_request(self, request_header_and_message):
        _, request = request_header_and_message
        identity = bytes(request.goal_id.uuid).hex()
        self.requests.append(identity)
        if self.original_request is None:
            self.original_request = request_header_and_message
            self.original_id = identity
        elif identity != self.original_id or self.reply_to_retry:
            await super()._execute_get_result_request(request_header_and_message)

    async def send_delayed_original(self):
        await super()._execute_get_result_request(self.original_request)


class ResultFixture(Fixture):
    def __init__(self, reply_to_retry):
        super().__init__()
        self.emergency_active = self.emergency_latched = False
        self.navigation_active = True
        self.undock_id = None
        self.first_undock_done = threading.Event()
        self.servers[1].destroy()
        self.servers[1] = self.result_server = ResultFaultServer(self, reply_to_retry)

    def follow(self, goal):
        first_undock = self.undock_id is None and goal.request.controller_id == "DockPath"
        if first_undock:
            self.undock_id = bytes(goal.goal_id.uuid).hex()
        outcome = super().follow(goal)
        if first_undock and goal.status == GoalStatus.STATUS_SUCCEEDED:
            self.first_undock_done.set()
        return outcome


def saved_checkpoint(checkpoint):
    return shlex.split(checkpoint.read_text().splitlines()[1])


def start_undock(fixture, checkpoint):
    fixture.await_state(lambda value: value.state == "Docked" and "StartMowing" in value.allowed_commands,
                        "docked start readiness")
    assert fixture.send("StartMowing", "undock").accepted
    fixture.await_state(lambda value: value.state == "Undocking", "active undock")
    uuid = until(lambda: fixture.undock_id, "exact undock UUID")
    fields = saved_checkpoint(checkpoint)
    assert fields[9] == f"follow_path:{uuid}"
    return uuid, fields[0]


def scenario(fixture, executor, executable, graph, checkpoint, reply_to_retry):
    with mission(executable, graph, checkpoint, "mode:=auto"):
        uuid, job = start_undock(fixture, checkpoint)
        until(fixture.first_undock_done.is_set, "terminal action status published")

        if reply_to_retry:
            until(lambda: any(event.reason_code == "UNDOCKED" for event in fixture.events),
                  "verified undock through recovered result payload", timeout=5)
        else:
            paused = fixture.await_state(
                lambda value: value.state == "Paused" and value.reason_code == "ACTION_RESULT_UNAVAILABLE"
                and "Resume" in value.allowed_commands, "paused with the exact terminal goal settled", timeout=5,
            )
            assert paused.job_id == job and paused.confirmed_index == 0
            assert not saved_checkpoint(checkpoint)[9]
            assert not fixture.output.enable_drive and not fixture.output.enable_blade
            assert not any(event.reason_code == "UNDOCKED" for event in fixture.events)

        assert fixture.result_server.requests.count(uuid) == 2, fixture.result_server.requests
        delayed = executor.create_task(fixture.result_server.send_delayed_original)
        until(delayed.done, "late original response sent")
        delayed.result()
        time.sleep(0.25)
        assert fixture.result_server.requests.count(uuid) == 2

        if reply_to_retry:
            assert sum(event.reason_code == "UNDOCKED" for event in fixture.events) == 1
        else:
            assert fixture.state.state == "Paused" and not fixture.output.enable_drive and not fixture.output.enable_blade
            assert fixture.send("Resume", "explicit-resume").accepted
            resumed = fixture.await_state(lambda value: value.reason_code == "MOWING_AUTHORIZED", "explicit resumption")
            assert resumed.job_id == paused.job_id


def emergency_scenario(fixture, executable, graph, checkpoint, terminal_before_trip):
    with mission(executable, graph, checkpoint):
        if not terminal_before_trip:
            fixture.allow_cancel_completion.clear()
        try:
            uuid, _ = start_undock(fixture, checkpoint)
            if terminal_before_trip:
                until(fixture.first_undock_done.is_set, "terminal action without its result")
            fixture.emergency_active = fixture.emergency_latched = True
            fixture.await_state(lambda value: value.state == "Emergency" and value.reason_code == "HARDWARE_EMERGENCY",
                                "physical emergency latched")
            if not terminal_before_trip:
                fixture.await_state(lambda value: value.substate == "PreviousActionPending",
                                    "handoff to exact-UUID recovery after cancel timeout", timeout=6)
                assert saved_checkpoint(checkpoint)[9] == f"follow_path:{uuid}"
                fixture.allow_cancel_completion.set()
            until(lambda: not saved_checkpoint(checkpoint)[9], "exact terminal status clears goal journal", timeout=6)
            assert fixture.state.state == "Emergency" and fixture.state.reason_code == "HARDWARE_EMERGENCY"
            assert not fixture.output.enable_drive and not fixture.output.enable_blade
            assert not any(event.reason_code == "UNDOCKED" for event in fixture.events)
        finally:
            fixture.allow_cancel_completion.set()


def main():
    executable, graph = map(Path, sys.argv[1:])
    rclpy.init()
    try:
        for case in ("retry", "missing", "terminal_emergency", "cancel_emergency"):
            fixture = ResultFixture(case == "retry")
            executor = MultiThreadedExecutor(num_threads=4)
            executor.add_node(fixture)
            worker = threading.Thread(target=executor.spin)
            firmware = threading.Thread(target=fixture.run_plant)
            worker.start()
            firmware.start()
            try:
                with tempfile.TemporaryDirectory() as temporary:
                    checkpoint = Path(temporary) / "checkpoint"
                    if case in ("retry", "missing"):
                        scenario(fixture, executor, executable, graph, checkpoint, case == "retry")
                    else:
                        emergency_scenario(fixture, executable, graph, checkpoint, case == "terminal_emergency")
            finally:
                fixture.finish_plant.set()
                firmware.join(timeout=3)
                executor.shutdown()
                worker.join(timeout=5)
                fixture.destroy_node()
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
