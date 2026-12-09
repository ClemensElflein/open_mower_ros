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
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool


def main():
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
    status, poses, odometry = [], [], []
    node.create_subscription(LocalizationStatus, "localization/status", status.append, 10)
    node.create_subscription(PoseWithCovarianceStamped, "localization/pose", poses.append, 10)
    node.create_subscription(Odometry, "odom", odometry.append, 10)
    estimator = subprocess.Popen(
        [
            sys.argv[1], "--ros-args", "-r", "__ns:=" + namespace,
            "-p", "local_cartesian:=true",
            "-p", "sensor_timeout:=0.45", "-p", "heading_timeout:=0.25",
            "-p", "heading_baseline:=0.25",
        ],
        start_new_session=True,
    )
    x = y = 0.0
    yaw = 0.6

    def orientation(pose):
        pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)

    def emit(duration, *, speed=0.0, gyro=0.0, wheel=0.0, turn=0.0, contact=False,
             dock_variance=None, fix=True, absolute=False, repeated_fix=None,
             repeated_wheel=None, repeated_gyro=None):
        nonlocal x, y, yaw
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
            encoder.header.stamp = repeated_wheel or (stamp - Duration(seconds=0.012)).to_msg()
            encoder.twist.linear.x, encoder.twist.angular.z = speed, wheel
            wheels.publish(encoder)
            imu = Imu()
            imu.header.stamp = repeated_gyro or stamp.to_msg()
            imu.angular_velocity.z = gyro
            gyros.publish(imu)
            power = HardwareStatus(online=True, charging=contact, dock_contact=contact)
            power.header.stamp = stamp.to_msg()
            hardware.publish(power)

            if now >= next_fix:
                next_fix += 0.10
                position = PoseWithCovarianceStamped()
                position.header.frame_id = "map"
                position.header.stamp = repeated_fix or stamp.to_msg()
                position.pose.pose.position.x, position.pose.pose.position.y = x, y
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
            until = time.monotonic() + 0.020
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=0.004)
            assert estimator.poll() is None
        assert status[first:], "Localization status missing"
        return status[first:]

    def check_yaw():
        q = poses[-1].pose.pose.orientation
        assert abs(math.remainder(2 * math.atan2(q.z, q.w) - yaw, 2 * math.pi)) < 0.10

    try:
        deadline = time.monotonic() + 10
        while any(pub.get_subscription_count() == 0 for pub in (permit, dock, fixes, wheels, gyros, hardware)):
            assert time.monotonic() < deadline, "Estimator did not connect"
            rclpy.spin_once(node, timeout_sec=0.05)

        assert not any(row.heading_valid for row in emit(0.5)), "Stationary GNSS cannot anchor yaw"
        permit.publish(Bool(data=False))
        assert emit(0.5, contact=True, dock_variance=0.0064)[-1].dock_pose_valid
        turning = emit(0.55, turn=0.7, wheel=0.7, gyro=0.7)
        assert not turning[-1].gnss_enabled and not turning[-1].position_valid
        assert not emit(1.0, speed=-0.3)[-1].heading_valid, "Gated GNSS must keep field pose unavailable"
        permit.publish(Bool(data=True))
        available = emit(0.85)[-1]
        assert available.position_valid and available.heading_valid, "Tracked dock yaw expired before field RTK"
        check_yaw()

        old = node.get_clock().now().to_msg()
        assert not emit(0.65, repeated_fix=old)[-1].heading_valid, "A repeated fix renewed a field pose"
        assert emit(0.65)[-1].heading_valid, "Fresh RTK and continuous heading should recover"
        assert not emit(0.45, fix=False)[-1].heading_valid, "Wheel and gyro cannot substitute for RTK"
        assert emit(0.6)[-1].heading_valid

        old = node.get_clock().now().to_msg()
        assert not emit(0.40, repeated_wheel=old, gyro=0.4, turn=0.4)[-1].heading_valid
        assert not emit(0.5)[-1].heading_valid, "Resumed stationary packets restored an interrupted heading"
        assert emit(1.1, speed=-0.34)[-1].heading_valid, "Supported reverse baseline did not restore yaw"
        check_yaw()

        old = node.get_clock().now().to_msg()
        assert not emit(0.40, repeated_gyro=old, wheel=0.4, turn=0.4)[-1].heading_valid
        assert not emit(0.5)[-1].heading_valid, "Resumed gyro after unobserved rotation restored yaw"
        assert emit(1.1, speed=0.34)[-1].heading_valid, "Supported forward baseline did not restore yaw"
        check_yaw()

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
        unsupported = emit(1.15, speed=-0.34, wheel=math.nan)[-1]
        assert unsupported.position_valid and not unsupported.heading_valid, "Unknown yaw qualified a motion baseline"
        assert math.isclose(odometry[-1].twist.twist.linear.x, -0.34), "Wheel speed was lost with wheel yaw"
        direct = emit(0.55, wheel=math.nan, absolute=True, gyro=0.4, turn=0.4)[-1]
        assert direct.odometry_valid and direct.position_valid and direct.heading_valid
        assert math.isclose(odometry[-1].twist.twist.angular.z, 0.4), "Measured gyro was lost with wheel yaw"
        check_yaw()
        resumed = emit(0.55)[-1]
        assert resumed.position_valid and not resumed.heading_valid, "Restored wheel rate revived an old heading"
        assert emit(1.1, speed=0.34)[-1].heading_valid, "Restored wheel rate did not qualify a new motion baseline"
        check_yaw()
    finally:
        if estimator.poll() is None:
            os.killpg(estimator.pid, signal.SIGINT)
            estimator.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
