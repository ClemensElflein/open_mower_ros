"""Exercise the installed estimator using independently timed sensor observations."""

import math
import os
import signal
import subprocess
import sys
import time

from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
from openmower_interfaces.msg import LocalizationStatus
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


def main():
    """Check position loss and yaw recovery during forward and reverse travel."""
    rclpy.init()
    node = rclpy.create_node("sensor_replay", namespace="/qualification")
    fixes = node.create_publisher(PoseWithCovarianceStamped, "hardware/gnss_local", qos_profile_sensor_data)
    wheels = node.create_publisher(TwistStamped, "hardware/twist", qos_profile_sensor_data)
    gyro = node.create_publisher(Imu, "hardware/imu", qos_profile_sensor_data)
    observations = []
    poses = []
    node.create_subscription(LocalizationStatus, "localization/status", observations.append, 10)
    node.create_subscription(PoseWithCovarianceStamped, "localization/pose", poses.append, 10)
    estimator = subprocess.Popen(
        [
            sys.argv[1],
            "--ros-args",
            "-r",
            "__ns:=/qualification",
            "-p",
            "local_cartesian:=true",
            "-p",
            "sensor_timeout:=0.30",
            "-p",
            "heading_timeout:=0.75",
        ],
        start_new_session=True,
    )
    x = 0.0

    def emit(duration, speed, fix=None, heading=False, repeat_stamp=None):
        """Advance the virtual rover with independently selected fix and heading data."""
        nonlocal x
        last = time.monotonic()
        end = last + duration
        while time.monotonic() < end:
            now = time.monotonic()
            x += speed * (now - last)
            last = now
            stamp = node.get_clock().now().to_msg()
            wheel = TwistStamped()
            wheel.header.stamp = stamp
            wheel.twist.linear.x = speed
            wheels.publish(wheel)
            imu = Imu()
            imu.header.stamp = stamp
            gyro.publish(imu)
            if fix:
                sample = PoseWithCovarianceStamped()
                sample.header.stamp = repeat_stamp or stamp
                sample.header.frame_id = "map"
                sample.pose.pose.position.x = x if fix == "truth" else x + 20
                sample.pose.covariance[0] = sample.pose.covariance[7] = 0.0004
                sample.pose.covariance[35] = 0.001 if heading else -1.0
                sample.pose.pose.orientation.w = 1.0
                fixes.publish(sample)
            rclpy.spin_once(node, timeout_sec=0.012)
            time.sleep(0.015)
            assert estimator.poll() is None
        deadline = time.monotonic() + 0.04
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.005)

    try:
        until = time.monotonic() + 10
        while (
            min(
                fixes.get_subscription_count(), wheels.get_subscription_count(), gyro.get_subscription_count()
            )
            < 1
        ):
            assert time.monotonic() < until, "Estimator did not subscribe to the sensor replay"
            rclpy.spin_once(node, timeout_sec=0.05)
        emit(0.5, 0.0, "truth")
        assert observations[-1].position_valid and not observations[-1].heading_valid, (
            "Stationary RTK invented a heading"
        )
        emit(0.45, 0.0, "truth", heading=True)
        assert observations[-1].heading_valid
        old_stamp = node.get_clock().now().to_msg()
        emit(1.0, 0.0, "truth", heading=True, repeat_stamp=old_stamp)
        assert not observations[-1].position_valid and not observations[-1].heading_valid, (
            "Duplicate fixes renewed validity"
        )
        emit(4.0, 1.1)
        assert not observations[-1].position_valid
        emit(0.45, 0.0, "outlier", heading=True)
        assert not observations[-1].position_valid and abs(poses[-1].pose.pose.position.x - x) < 0.6
        emit(0.6, 0.0, "truth")
        assert observations[-1].position_valid and not observations[-1].heading_valid, (
            "Plausible recovered RTK did not reacquire"
        )
        emit(1.2, -0.8, "truth")
        assert observations[-1].heading_valid, "Signed reverse baseline failed to establish heading"
        q = poses[-1].pose.pose.orientation
        assert abs(2 * math.atan2(q.z, q.w)) < 0.2, "Reverse travel was mistaken for vehicle yaw"
    finally:
        if estimator.poll() is None:
            os.killpg(estimator.pid, signal.SIGINT)
            estimator.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
