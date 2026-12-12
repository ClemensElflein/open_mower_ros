"""The external wire receiver and simulated feedback for the installed ROS action."""

import math
import subprocess
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Odometry
from openmower_interfaces.msg import HardwareStatus, LocalizationStatus, Perimeter
from openmower_interfaces.srv import PerimeterControl
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


class Fixture(Node):
    """Model the receiver, board and vehicle motion used by the perimeter controller."""

    def __init__(self):
        """Connect a simulated perimeter receiver and record controller commands."""
        super().__init__("perimeter_supplier_fixture")
        self.signal_pub = self.create_publisher(Perimeter, "/mower/perimeter", 10)
        self.hw_pub = self.create_publisher(HardwareStatus, "hardware/status", qos_profile_sensor_data)
        self.odom_pub = self.create_publisher(Odometry, "odom", qos_profile_sensor_data)
        self.loc_pub = self.create_publisher(LocalizationStatus, "localization/status", qos_profile_sensor_data)
        self.velocity_sub = self.create_subscription(
            TwistStamped, "perimeter/cmd_vel", self.velocity, qos_profile_sensor_data
        )
        self.service = self.open_listener()
        self.action = ActionClient(self, FollowPath, "perimeter/follow_path")
        self.timer = self.create_timer(0.025, self.publish)
        self.requests = []
        self.selected = 0
        self.reset("dock")

    def open_listener(self):
        """Expose the receiver service that selects a perimeter signal."""
        return self.create_service(PerimeterControl, "/mower_service/perimeter_listen", self.listen)

    def reset(self, scenario):
        """Clear observations and select the next receiver scenario."""
        self.scenario = scenario
        self.x = self.y = self.yaw = 0.0
        self.latest = None
        self.last_tick = time.monotonic()
        self.last_command = 0.0
        self.commands = []
        self.signal_fault = None
        self.freeze = False
        self.freeze_stamp = False
        self.pose_stamp = None
        self.contact = scenario == "undock"
        self.turn_seen = False

    def listen(self, request, response):
        """Record the requested channel and select it for subsequent samples."""
        self.requests.append(request.listen_on)
        self.selected = request.listen_on
        return response

    def velocity(self, msg):
        """Track the latest command and its arrival time for stop checks."""
        self.latest = msg
        self.last_command = time.monotonic()
        self.commands.append(msg)

    def publish(self):
        """Generate signal and motion observations for the active scenario."""
        current = time.monotonic()
        dt = min(current - self.last_tick, 0.075)
        self.last_tick = current
        if self.latest is not None and current - self.last_command < 0.2 and not self.freeze:
            twist = self.latest.twist
            self.yaw += dt * twist.angular.z
            self.x += dt * twist.linear.x * math.cos(self.yaw)
            self.y += dt * twist.linear.x * math.sin(self.yaw)
        if self.scenario == "dock":
            self.contact = self.x > 0.42
        elif self.scenario == "undock":
            self.contact = self.x > -0.08
            self.turn_seen = self.turn_seen or self.yaw < -2.6

        stamp = self.get_clock().now().to_msg()
        hw = HardwareStatus()
        hw.header.stamp = stamp
        hw.session_id = "supplier-fixture"
        hw.online = hw.emergency_known = hw.drive_ready = True
        hw.dock_contact = hw.charging = self.contact
        self.hw_pub.publish(hw)
        loc = LocalizationStatus()
        loc.header.stamp = stamp
        loc.odometry_valid = True
        self.loc_pub.publish(loc)
        odom = Odometry()
        if not self.freeze_stamp or self.pose_stamp is None:
            self.pose_stamp = stamp
        odom.header.stamp = self.pose_stamp
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(self.yaw / 2)
        odom.pose.pose.orientation.w = math.cos(self.yaw / 2)
        self.odom_pub.publish(odom)

        if not self.selected or self.signal_fault == "lost":
            return
        if self.signal_fault == "invalid":
            signal = Perimeter(left=float("nan"), center=0.0, right=-20.0)
        elif self.scenario == "undock":
            signal = Perimeter(left=20.0, center=0.0, right=-20.0 if self.turn_seen else 20.0)
        elif self.scenario == "dock" and self.x > 0.06:
            signal = Perimeter(left=20.0, center=4.0, right=-20.0 if self.yaw < -0.12 else 20.0)
        else:
            signal = Perimeter(left=-20.0, center=-15.0, right=-20.0)
        self.signal_pub.publish(signal)


def wait(node, predicate, timeout=5.0):
    """Process callbacks until the predicate succeeds or the deadline expires."""
    deadline = time.monotonic() + timeout
    while not predicate():
        if time.monotonic() >= deadline:
            raise TimeoutError("fixture condition timed out")
        rclpy.spin_once(node, timeout_sec=0.025)


def spin(node, seconds):
    """Run the perimeter fixture for the specified number of seconds."""
    end = time.monotonic() + seconds
    wait(node, lambda: time.monotonic() >= end, timeout=seconds + 1)


def goal(node, controller, distance=1.0, accepted=True):
    """Send a path goal to the selected controller and check admission."""
    request = FollowPath.Goal()
    request.controller_id = controller
    request.path.header.frame_id = "map"
    for x in (0.0, distance):
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.pose.position.x = x
        pose.pose.orientation.w = 1.0
        request.path.poses.append(pose)
    future = node.action.send_goal_async(request)
    wait(node, future.done)
    handle = future.result()
    assert handle.accepted == accepted, controller
    return handle


def result(node, future, status, timeout=5.0):
    """Require the expected terminal action status and return the controller result."""
    wait(node, future.done, timeout)
    response = future.result()
    assert response.status == status, (response.status, response.result.error_msg)
    return response.result


def stopped(node, expected_requests, since):
    """Check listener cleanup and the final velocity commands after a goal."""
    wait(node, lambda: node.requests[since:] == expected_requests and node.latest is not None and
         node.latest.twist.linear.x == 0.0 and node.latest.twist.angular.z == 0.0)
    assert all(
        cmd.header.frame_id == "base_link" and (cmd.header.stamp.sec or cmd.header.stamp.nanosec)
        and abs(cmd.twist.linear.x) <= 0.1 and abs(cmd.twist.angular.z) <= 0.5
        for cmd in node.commands
    )


def main(binary):
    """Exercise the installed perimeter supplier against simulated receiver inputs."""
    rclpy.init()
    fixture = Fixture()
    process = subprocess.Popen([binary])
    try:
        assert fixture.action.wait_for_server(timeout_sec=10.0)
        goal(fixture, "perimeter_dock:0", accepted=False)
        goal(fixture, "perimeter_undock:3", accepted=False)
        goal(fixture, "perimeter_undock:-2", distance=0.4, accepted=False)

        since = len(fixture.requests)
        docking = goal(fixture, "perimeter_dock:1")
        goal(fixture, "perimeter_dock:-2", accepted=False)
        assert not fixture.get_publishers_info_by_topic("hardware/command")
        assert result(fixture, docking.get_result_async(), GoalStatus.STATUS_SUCCEEDED, timeout=12).error_code == 0
        assert fixture.contact and fixture.x > 0.42
        assert any(cmd.twist.angular.z < 0.0 for cmd in fixture.commands)
        stopped(fixture, [1, 0], since)

        fixture.reset("undock")
        since = len(fixture.requests)
        undocking = goal(fixture, "perimeter_undock:-2", distance=0.75).get_result_async()
        wait(fixture, lambda: fixture.turn_seen and fixture.latest.twist.linear.x > 0.0, timeout=15)
        assert not fixture.contact and fixture.x < -0.5
        assert any(cmd.twist.linear.x < 0.0 for cmd in fixture.commands)
        assert any(cmd.twist.angular.z < 0.0 for cmd in fixture.commands)
        fixture.freeze = True
        spin(fixture, 0.8)
        assert not undocking.done(), "commanded motion counted as an observed exit"
        fixture.freeze = False
        assert result(fixture, undocking, GoalStatus.STATUS_SUCCEEDED).error_code == 0
        assert math.hypot(fixture.x, fixture.y) >= 0.75
        stopped(fixture, [2, 0], since)

        for fault, detail in [("lost", "stale"), ("invalid", "weak"), ("odom", "odometry")]:
            fixture.reset("fault")
            since = len(fixture.requests)
            motion = goal(fixture, "perimeter_dock:-1").get_result_async()
            wait(fixture, lambda: fixture.latest is not None and fixture.latest.twist.linear.x > 0.0)
            if fault == "odom":
                fixture.freeze_stamp = True
            else:
                fixture.signal_fault = fault
            failure = result(fixture, motion, GoalStatus.STATUS_ABORTED)
            assert detail in failure.error_msg, failure.error_msg
            stopped(fixture, [1, 0], since)

        fixture.reset("cancel")
        since = len(fixture.requests)
        motion = goal(fixture, "perimeter_dock:2")
        wait(fixture, lambda: fixture.latest is not None and fixture.latest.twist.linear.x > 0.0)
        cancellation = motion.cancel_goal_async()
        wait(fixture, cancellation.done)
        assert cancellation.result().goals_canceling
        result(fixture, motion.get_result_async(), GoalStatus.STATUS_CANCELED)
        stopped(fixture, [2, 0], since)

        fixture.reset("driver")
        since = len(fixture.requests)
        motion = goal(fixture, "perimeter_dock:2").get_result_async()
        wait(fixture, lambda: fixture.latest is not None and fixture.latest.twist.linear.x > 0.0)
        fixture.destroy_service(fixture.service)
        failure = result(fixture, motion, GoalStatus.STATUS_ABORTED)
        assert "listener disconnected" in failure.error_msg, failure.error_msg
        assert fixture.latest.twist.linear.x == 0.0
        goal(fixture, "perimeter_dock:2", accepted=False)
        fixture.service = fixture.open_listener()
        stopped(fixture, [2, 0], since)
    finally:
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
        fixture.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main(sys.argv[1])
