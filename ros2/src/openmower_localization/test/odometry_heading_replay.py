"""Replay a single-antenna receiver and independently stamped wheel and gyro feedback."""

import math
import os
import signal
import subprocess
import sys
import time

from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
from nav_msgs.msg import Odometry
from openmower_interfaces.msg import HardwareStatus, LocalizationStatus
import rclpy
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool


#: GNSS displacement in meters required to establish yaw.
HEADING_BASELINE = 0.25
#: Seconds between receiver fixes.
FIX_PERIOD = 0.10
#: Seconds between expected estimator status updates.
STATUS_PERIOD = 0.10
#: Seconds between simulated motion samples.
MOTION_PERIOD = 0.020


def main():
    """Exercise heading confidence during turns, stale inputs and sensor disagreement."""
    rclpy.init()
    namespace = "/odometry_heading_replay"
    node = rclpy.create_node("replay", namespace=namespace)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    permit = node.create_publisher(Bool, "localization/use_gnss", latched)
    dock = node.create_publisher(PoseWithCovarianceStamped, "localization/dock_reference", latched)
    fixes = node.create_publisher(PoseWithCovarianceStamped, "hardware/gnss_local", qos_profile_sensor_data)
    wheels = node.create_publisher(TwistStamped, "hardware/twist", qos_profile_sensor_data)
    gyros = node.create_publisher(Imu, "hardware/imu", qos_profile_sensor_data)
    hardware = node.create_publisher(HardwareStatus, "hardware/status", qos_profile_sensor_data)
    status, poses, odometry, anchors = [], [], [], []
    node.create_subscription(LocalizationStatus, "localization/status", status.append, 10)
    node.create_subscription(PoseWithCovarianceStamped, "localization/pose", poses.append, 10)
    node.create_subscription(Odometry, "odom", odometry.append, 10)
    node.create_subscription(PoseWithCovarianceStamped, "localization/comparison/accepted_gnss_heading",
                             anchors.append, qos_profile_sensor_data)
    estimator = subprocess.Popen(
        [
            sys.argv[1], "--ros-args", "-r", "__ns:=" + namespace,
            "-p", "local_cartesian:=true", "-p", "comparison_inputs:=true",
            "-p", "sensor_timeout:=0.45", "-p", "heading_timeout:=0.25",
            "-p", f"heading_baseline:={HEADING_BASELINE}",
        ],
        start_new_session=True,
    )
    x = y = 0.0
    fix_position = (x, y)
    yaw = 0.6

    def orientation(pose):
        """Encode the simulated yaw as a planar pose quaternion."""
        pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)

    def emit(duration, *, speed=0.0, gyro=0.0, wheel=0.0, turn=0.0, contact=False, charging=None,
             dock_variance=None, fix=True, absolute=False, repeated_fix=None,
             repeated_wheel=None, repeated_gyro=None, complete=None, wheel_delay=0.012, previous_wheel=None,
             wheel_through=None):
        """Integrate test motion and return status updates for this interval."""
        nonlocal x, y, yaw, fix_position
        start = node.get_clock().now()
        last = time.monotonic()
        stop = last + duration
        first = len(status)
        next_fix = last
        while time.monotonic() < stop:
            now = time.monotonic()
            stamp = node.get_clock().now()
            dt = now - last
            last = now
            yaw += turn * dt
            x += speed * math.cos(yaw) * dt
            y += speed * math.sin(yaw) * dt

            encoder = TwistStamped()
            capture = stamp - Duration(seconds=wheel_delay)
            if wheel_through is not None:
                capture = min(capture, wheel_through)
            encoder.header.stamp = repeated_wheel or capture.to_msg()
            encoder.twist.linear.x = speed
            encoder.twist.angular.z = previous_wheel if previous_wheel is not None and capture < start else wheel
            wheels.publish(encoder)
            imu = Imu()
            imu.header.stamp = repeated_gyro or stamp.to_msg()
            imu.angular_velocity.z = gyro
            gyros.publish(imu)
            power = HardwareStatus(online=True, charging=contact if charging is None else charging,
                                   dock_contact=contact)
            power.header.stamp = stamp.to_msg()
            hardware.publish(power)

            if now >= next_fix:
                next_fix += FIX_PERIOD
                position = PoseWithCovarianceStamped()
                position.header.frame_id = "map"
                position.header.stamp = repeated_fix or stamp.to_msg()
                fix_position = x, y
                position.pose.pose.position.x, position.pose.pose.position.y = fix_position
                position.pose.covariance[0] = position.pose.covariance[7] = 0.0004 if fix else -1.0
                position.pose.covariance[35] = 0.0009 if absolute else -1.0
                position.pose.pose.orientation.w = 1.0
                if absolute:
                    orientation(position.pose.pose)
                fixes.publish(position)
                if dock_variance is not None:
                    position.header.stamp = stamp.to_msg()
                    position.pose.covariance[35] = dock_variance
                    orientation(position.pose.pose)
                    dock.publish(position)
            until = time.monotonic() + MOTION_PERIOD
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=0.004)
            assert estimator.poll() is None
            if complete is not None and complete():
                break
        assert status[first:], "Localization status missing"
        return status[first:]

    def check_yaw():
        """Compare the latest quaternion with the simulated yaw across angle wrap."""
        q = poses[-1].pose.pose.orientation
        assert abs(math.remainder(2 * math.atan2(q.z, q.w) - yaw, 2 * math.pi)) < 0.10

    def recovery_duration(speed):
        """Allow time to travel the baseline and receive the confirming fixes."""
        # A straight baseline starts after the 150 ms motion qualification.
        # Allow receiver epochs for both endpoints and one best-effort delivery gap,
        # then a status publication and the following independently stamped pose.
        return 0.15 + HEADING_BASELINE / abs(speed) + 3 * FIX_PERIOD + STATUS_PERIOD + 2 * MOTION_PERIOD

    def recover_heading(speed, error):
        """Drive a signed baseline and verify the recovered heading against ground truth."""
        start = x, y
        first = len(status)
        first_anchor = len(anchors)

        def confirmed():
            """Wait for a new heading anchor and pose after enough displacement."""
            if len(status) == first or not status[-1].heading_valid:
                return False
            assert math.dist(start, fix_position) >= HEADING_BASELINE, "Heading recovered before sufficient GNSS travel"
            return (len(anchors) > first_anchor and bool(poses)
                    and Time.from_msg(poses[-1].header.stamp) >= Time.from_msg(status[-1].header.stamp))

        emit(recovery_duration(speed), speed=speed, complete=confirmed)
        assert confirmed(), f"{error} after {math.dist(start, fix_position):.3f} m of GNSS travel"
        check_yaw()

    try:
        deadline = time.monotonic() + 10
        while any(pub.get_subscription_count() == 0 for pub in (permit, dock, fixes, wheels, gyros, hardware)):
            assert time.monotonic() < deadline, "Estimator did not connect"
            rclpy.spin_once(node, timeout_sec=0.05)

        assert not any(row.heading_valid for row in emit(0.5)), "Stationary GNSS cannot anchor yaw"
        permit.publish(Bool(data=False))
        assert emit(0.5, contact=True, dock_variance=0.0064)[-1].dock_pose_valid
        for stream in ("repeated_wheel", "repeated_gyro"):
            frozen = {stream: node.get_clock().now().to_msg()}
            held = emit(0.34, contact=True, **frozen)[-1]
            assert held.dock_pose_valid and held.odometry_valid and not held.position_valid
            assert not held.heading_valid and held.fault_code == "HEADING_MOTION_STALE", stream
            assert not emit(0.35, contact=True)[-1].heading_valid, "Stationary feedback revived the dock heading"
            renewed = emit(0.5, contact=True, dock_variance=0.0064)[-1]
            assert renewed.dock_pose_valid and renewed.heading_valid, "A fresh dock reference did not restore yaw"
        unpowered = emit(0.3, contact=True, charging=False)[-1]
        assert not unpowered.dock_pose_valid and not unpowered.position_valid and unpowered.odometry_valid
        assert unpowered.heading_valid, "Opening charging during the GNSS gate lost a verified local heading"
        lost = emit(0.34, contact=True, charging=False, repeated_gyro=node.get_clock().now().to_msg())[-1]
        assert lost.odometry_valid and not lost.heading_valid, "Stale gyro qualified heading with GNSS gated"
        assert emit(0.5, contact=True, dock_variance=0.0064)[-1].heading_valid
        turning = emit(0.55, turn=0.7, wheel=0.7, gyro=0.7)
        assert not turning[-1].gnss_enabled and not turning[-1].position_valid and turning[-1].heading_valid
        reversed_local = emit(1.0, speed=-0.3)[-1]
        assert not reversed_local.position_valid and reversed_local.heading_valid
        permit.publish(Bool(data=True))
        available = emit(0.85)[-1]
        assert available.position_valid and available.heading_valid, "Tracked dock yaw expired before field RTK"
        assert not anchors, "Dock alignment was reported as a GNSS heading anchor"
        check_yaw()

        old = node.get_clock().now().to_msg()
        assert not emit(0.65, repeated_fix=old)[-1].heading_valid, "A repeated fix renewed a field pose"
        assert emit(0.65)[-1].heading_valid, "Fresh RTK and continuous heading should recover"
        assert not emit(0.45, fix=False)[-1].heading_valid, "Wheel and gyro cannot substitute for RTK"
        assert emit(0.6)[-1].heading_valid

        old = node.get_clock().now().to_msg()
        frozen_wheel = emit(0.40, repeated_wheel=old, gyro=0.4, turn=0.4)[-1]
        assert frozen_wheel.position_valid and not frozen_wheel.heading_valid
        assert not emit(0.5)[-1].heading_valid, "Resumed stationary packets restored an interrupted heading"
        recover_heading(-0.34, "Supported reverse baseline did not restore yaw")

        old = node.get_clock().now().to_msg()
        frozen_gyro = emit(0.40, repeated_gyro=old, wheel=0.4, turn=0.4)[-1]
        assert frozen_gyro.position_valid and not frozen_gyro.heading_valid
        assert not emit(0.5)[-1].heading_valid, "Resumed gyro after unobserved rotation restored yaw"
        recover_heading(0.34, "Supported forward baseline did not restore yaw")

        disputed = emit(0.4, wheel=0.45)[-1]
        assert disputed.position_valid and not disputed.heading_valid, "Fresh contradictory rotation was accepted"
        assert not emit(0.4)[-1].heading_valid
        assert emit(0.5, contact=True, dock_variance=0.0625)[-1].dock_pose_valid
        assert emit(0.3)[-1].heading_valid
        uncertain = emit(1.15, gyro=0.06)[-1]
        assert uncertain.position_valid and not uncertain.heading_valid, "Accumulated disagreement never spent confidence"

        assert emit(0.5, contact=True, dock_variance=0.0064)[-1].dock_pose_valid
        unknown_rate = emit(0.55, wheel=math.nan, contact=True, dock_variance=0.0064)[-1]
        assert unknown_rate.position_valid and unknown_rate.odometry_valid, "Unknown yaw disabled linear odometry"
        assert not unknown_rate.dock_pose_valid and not unknown_rate.heading_valid
        unsupported = emit(recovery_duration(-0.34), speed=-0.34, wheel=math.nan)
        assert unsupported[-1].position_valid and not any(row.heading_valid for row in unsupported), (
            "Unknown yaw qualified a motion baseline"
        )
        assert math.isclose(odometry[-1].twist.twist.linear.x, -0.34), "Wheel speed was lost with wheel yaw"
        previous_anchors = len(anchors)
        direct = emit(0.55, wheel=math.nan, absolute=True, gyro=0.4, turn=0.4)[-1]
        assert direct.odometry_valid and direct.position_valid and direct.heading_valid
        assert len(anchors) == previous_anchors, "Receiver-direct heading was reported as a tracked GNSS anchor"
        assert math.isclose(odometry[-1].twist.twist.angular.z, 0.4), "Measured gyro was lost with wheel yaw"
        check_yaw()
        resumed = emit(0.55)[-1]
        assert resumed.position_valid and not resumed.heading_valid, "Restored wheel rate revived an old heading"
        recover_heading(0.34, "Restored wheel rate did not qualify a new motion baseline")

        # A quarter-radian anchor leaves 0.05 rad of the heading budget. During
        # this turn the valid, delayed encoder data trails the current gyro
        # angle by about 0.064 rad. This difference is motion between epochs.
        delay = 0.08
        assert emit(0.5, contact=True, dock_variance=0.0625, wheel_delay=delay)[-1].dock_pose_valid
        steady_from = node.get_clock().now() + Duration(seconds=0.30)
        turning = emit(0.75, turn=0.8, gyro=0.8, wheel=0.8, wheel_delay=delay, previous_wheel=0.0)
        steady_turn = [row for row in turning if Time.from_msg(row.header.stamp) >= steady_from]
        assert steady_turn and all(row.heading_valid for row in steady_turn), "Wheel latency spent verified turning yaw"
        check_yaw()

        # Start the rate change just after a status. Deliver fresh delayed
        # wheel history through the earlier turn only, without bracketing the
        # faster gyro. Keep the delay fixed so wheel epochs never jump back.
        first = len(status)
        emit(2 * STATUS_PERIOD, turn=0.8, gyro=0.8, wheel=0.8, wheel_delay=delay,
             complete=lambda: len(status) > first)
        wheel_through = node.get_clock().now()
        pending = emit(0.12, turn=3.0, gyro=3.0, wheel=0.8, wheel_delay=delay, wheel_through=wheel_through)
        assert any(row.position_valid and row.odometry_valid and not row.heading_valid
                   and row.fault_code == "HEADING_CONFIDENCE_EXHAUSTED" for row in pending), (
            "Expected confidence exhaustion from unbracketed rotation",
            [(row.position_valid, row.odometry_valid, row.heading_valid, row.fault_code) for row in pending],
        )

        assert frozen_wheel.fault_code == frozen_gyro.fault_code == "HEADING_MOTION_STALE"
        assert disputed.fault_code == "HEADING_MOTION_DISAGREEMENT"
        assert uncertain.fault_code == "HEADING_CONFIDENCE_EXHAUSTED"
        assert unknown_rate.fault_code == "HEADING_MOTION_UNAVAILABLE"
    finally:
        if estimator.poll() is None:
            os.killpg(estimator.pid, signal.SIGINT)
            estimator.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
