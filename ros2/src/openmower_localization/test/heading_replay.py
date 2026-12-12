"""Replay paired absolute position and heading through the reference estimator."""

import math
import os
import signal
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
from openmower_interfaces.msg import GnssHeading, LocalizationStatus
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus


def main():
    """Test frame, uncertainty and freshness checks for absolute heading."""
    rclpy.init()
    node = rclpy.create_node("heading_replay", namespace="/heading_replay")
    fix_pub = node.create_publisher(NavSatFix, "hardware/fix", qos_profile_sensor_data)
    heading_pub = node.create_publisher(GnssHeading, "hardware/gnss_heading", qos_profile_sensor_data)
    wheel_pub = node.create_publisher(TwistStamped, "hardware/twist", qos_profile_sensor_data)
    imu_pub = node.create_publisher(Imu, "hardware/imu", qos_profile_sensor_data)
    status, poses = [], []
    node.create_subscription(LocalizationStatus, "localization/status", status.append, 10)
    node.create_subscription(PoseWithCovarianceStamped, "localization/pose", poses.append, 10)
    proc = subprocess.Popen(
        [
            sys.argv[1], "--ros-args", "-r", "__ns:=/heading_replay",
            "-p", "datum_set:=true", "-p", "datum_lat:=50.0", "-p", "datum_long:=9.0",
            "-p", "heading_timeout:=0.30",
        ],
        start_new_session=True,
    )

    def emit(seconds, *, fixed=True, frame="map", variance=0.0009, lag=0.0, heading_first=False, wheel_yaw=0.0):
        """Return only the status samples observed during this input interval."""
        start = len(status)
        stop = time.monotonic() + seconds
        while time.monotonic() < stop:
            now = node.get_clock().now()
            stamp = now.to_msg()
            imu = Imu()
            imu.header.stamp = stamp
            imu_pub.publish(imu)
            wheel = TwistStamped()
            wheel.header.stamp = stamp
            wheel.twist.angular.z = wheel_yaw
            wheel_pub.publish(wheel)
            fix = NavSatFix()
            fix.header.stamp = stamp
            fix.header.frame_id = "gps"
            fix.latitude, fix.longitude = 50.0, 9.0
            fix.status.status = NavSatStatus.STATUS_GBAS_FIX if fixed else NavSatStatus.STATUS_FIX
            fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
            fix.position_covariance[0] = 0.0004
            fix.position_covariance[4] = 0.0009
            heading = GnssHeading(yaw_rad=0.8, variance_rad2=variance or 0.0)
            heading.header.stamp = (now - Duration(seconds=lag)).to_msg()
            heading.header.frame_id = frame
            if heading_first and variance is not None:
                heading_pub.publish(heading)
                time.sleep(0.005)
            fix_pub.publish(fix)
            if not heading_first and variance is not None:
                time.sleep(0.005)
                heading_pub.publish(heading)
            rclpy.spin_once(node, timeout_sec=0.025)
            time.sleep(0.01)
        assert proc.poll() is None
        assert status[start:], "Localization status missing"
        return status[start:]

    try:
        until = time.monotonic() + 10
        while any(pub.get_subscription_count() == 0 for pub in (fix_pub, heading_pub, wheel_pub, imu_pub)):
            assert time.monotonic() < until, "Estimator did not connect"
            rclpy.spin_once(node, timeout_sec=0.05)
        for settings in (dict(frame="gps"), dict(variance=0.08), dict(lag=0.02), dict(fixed=False)):
            assert not any(row.heading_valid for row in emit(0.35, **settings)), settings
        valid = emit(0.5, heading_first=True)[-1]
        assert valid.position_valid and valid.heading_valid
        assert math.isclose(valid.position_accuracy, 0.03)
        orientation = poses[-1].pose.pose.orientation
        assert abs(2 * math.atan2(orientation.z, orientation.w) - 0.8) < 0.04
        expired = emit(0.55, variance=None)[-1]
        assert expired.position_valid and not expired.heading_valid
        assert emit(0.5)[-1].heading_valid, "Heading did not recover when fix arrived first"
        independent = emit(0.6, wheel_yaw=math.nan)[-1]
        assert independent.odometry_valid and independent.position_valid and independent.heading_valid
        lost = emit(0.4, fixed=False, variance=None)[-1]
        assert not lost.position_valid and not lost.heading_valid and lost.position_accuracy == -1.0
    finally:
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            proc.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
