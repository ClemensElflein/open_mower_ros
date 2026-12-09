"""Verify receiver course through the installed localization node."""

import math
import os
import signal
import subprocess
import sys
import time

from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
from openmower_interfaces.msg import GnssCourse, LocalizationStatus
import rclpy
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus


def main():
    rclpy.init()
    node = rclpy.create_node("course_replay", namespace="/course_replay")
    fix_pub = node.create_publisher(NavSatFix, "hardware/fix", qos_profile_sensor_data)
    course_pub = node.create_publisher(GnssCourse, "hardware/gnss_course", qos_profile_sensor_data)
    wheel_pub = node.create_publisher(TwistStamped, "hardware/twist", qos_profile_sensor_data)
    imu_pub = node.create_publisher(Imu, "hardware/imu", qos_profile_sensor_data)
    status = []
    poses = []
    node.create_subscription(LocalizationStatus, "localization/status", status.append, 10)
    node.create_subscription(PoseWithCovarianceStamped, "localization/pose", poses.append, 10)
    estimator = subprocess.Popen(
        [
            sys.argv[1], "--ros-args", "-r", "__ns:=/course_replay",
            "-p", "datum_set:=true", "-p", "datum_lat:=50.0", "-p", "datum_long:=9.0",
            "-p", "antenna_offset_x:=0.40", "-p", "antenna_offset_y:=0.10",
            "-p", "heading_timeout:=0.45",
        ],
        start_new_session=True,
    )

    def publish_motion(now, wheel_speed, gyro_rate=0., wheel_delay=0.):
        wheel = TwistStamped()
        wheel.header.stamp = (now - Duration(seconds=wheel_delay)).to_msg()
        wheel.twist.linear.x = wheel_speed
        wheel_pub.publish(wheel)
        imu = Imu()
        imu.header.stamp = now.to_msg()
        imu.angular_velocity.z = gyro_rate
        imu_pub.publish(imu)

    def fix_message(stamp, rtk=True):
        fix = NavSatFix()
        fix.header.stamp = stamp
        fix.header.frame_id = "gps"
        fix.latitude, fix.longitude = 50., 9.
        fix.status.status = NavSatStatus.STATUS_GBAS_FIX if rtk else NavSatStatus.STATUS_FIX
        fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        fix.position_covariance[0] = fix.position_covariance[4] = 0.0004
        return fix

    def emit(duration, wheel_speed, gyro_rate=0., variance=0.005, reported_speed=None,
             rtk=True, paired=True, wheel_delay=0., course_first=False, course_stamp=None):
        deadline = time.monotonic() + duration
        yaw = 0.55
        while time.monotonic() < deadline:
            now = node.get_clock().now()
            stamp = now.to_msg()
            publish_motion(now, wheel_speed, gyro_rate, wheel_delay)
            fix = fix_message(stamp, rtk)
            course = GnssCourse()
            course.header.stamp = course_stamp or (
                stamp if paired else (now - Duration(seconds=0.008)).to_msg()
            )
            course.header.frame_id = "gps"
            # The antenna on the moving, reversing chassis follows a
            # different course from the base. True and grid ENU coincide here.
            forward, lateral = wheel_speed - 0.10 * gyro_rate, 0.40 * gyro_rate
            course.course_rad = math.remainder(yaw + math.atan2(lateral, forward), 2 * math.pi)
            course.variance_rad2 = variance
            course.speed_mps = math.hypot(forward, lateral) if reported_speed is None else reported_speed
            if course_first:
                course_pub.publish(course)
                time.sleep(0.005)
                fix_pub.publish(fix)
            else:
                fix_pub.publish(fix)
                time.sleep(0.005)
                course_pub.publish(course)
            rclpy.spin_once(node, timeout_sec=0.01)
            time.sleep(0.015)
        assert estimator.poll() is None

    try:
        deadline = time.monotonic() + 10
        while min(pub.get_subscription_count() for pub in (fix_pub, course_pub, wheel_pub, imu_pub)) < 1:
            assert time.monotonic() < deadline, "Estimator did not connect to the course replay"
            rclpy.spin_once(node, timeout_sec=0.05)

        rejected = [
            ("stationary wheels", {"wheel_speed": 0., "reported_speed": 0.22}),
            ("insufficient GNSS speed", {"wheel_speed": -0.22, "reported_speed": 0.08}),
            ("rotation about the antenna lever arm", {"wheel_speed": 0., "gyro_rate": 0.7}),
            ("fast turn while reversing", {"wheel_speed": -0.22, "gyro_rate": 0.30}),
            ("low directional confidence", {"wheel_speed": -0.22, "variance": 0.10}),
            ("course from another fix epoch", {"wheel_speed": -0.22, "paired": False}),
            ("non-RTK-fixed position", {"wheel_speed": -0.22, "rtk": False}),
            ("GNSS speed inconsistent with the wheels", {"wheel_speed": -0.22, "reported_speed": 0.80}),
        ]
        for reason, inputs in rejected:
            first = len(status)
            emit(0.35, **inputs)
            assert status[first:] and all(not row.heading_valid for row in status[first:]), reason
        # Drain the previous aligned readings before assessing a delayed encoder stream.
        emit(0.30, -0.22, wheel_delay=0.20, variance=0.10)
        first = len(status)
        emit(0.35, -0.22, wheel_delay=0.20)
        assert status[first:] and all(not row.heading_valid for row in status[first:])
        assert status[-1].position_valid and status[-1].odometry_valid

        # The receiver measured eastward movement while the wheels drove
        # forwards. The paired measurements arrive after a stop and reversal.
        emit(0.35, 0.12, variance=0.10)
        first = len(status)
        start = time.monotonic()
        capture = node.get_clock().now()
        publish_motion(capture, 0.12)
        time.sleep(0.025)
        publish_motion(node.get_clock().now(), 0.)
        time.sleep(0.025)
        publish_motion(node.get_clock().now(), -0.12)
        time.sleep(max(0., 0.085 - (time.monotonic() - start)))
        # True yaw is zero, so an eastward course from this epoch cannot
        # support a heading of pi when compared with the reverse motion.
        fix = fix_message(capture.to_msg())
        fix_pub.publish(fix)
        course_pub.publish(GnssCourse(header=fix.header, course_rad=0., variance_rad2=0.005, speed_mps=0.12))
        deadline = time.monotonic() + 0.26
        while time.monotonic() < deadline:
            publish_motion(node.get_clock().now(), -0.12)
            rclpy.spin_once(node, timeout_sec=0.01)
            time.sleep(0.015)
        assert status[-1].position_valid and status[-1].odometry_valid
        assert status[first:] and all(not row.heading_valid for row in status[first:]), (
            "The pre-reversal GNSS course established yaw using post-reversal wheel direction"
        )

        emit(0.40, -0.22, gyro_rate=0.12, course_first=True)
        assert status[-1].heading_valid, "Time-aligned reverse course did not establish yaw"
        orientation = poses[-1].pose.pose.orientation
        assert abs(2 * math.atan2(orientation.z, orientation.w) - 0.55) < 0.07, orientation

        # A continuously published copy of a past measurement must not prolong heading validity.
        old_stamp = node.get_clock().now().to_msg()
        emit(0.70, -0.22, course_stamp=old_stamp)
        assert status[-1].position_valid and not status[-1].heading_valid
        emit(0.40, -0.22)
        assert status[-1].heading_valid, "A fresh course after its paired fix did not restore yaw"
    finally:
        if estimator.poll() is None:
            os.killpg(estimator.pid, signal.SIGINT)
            estimator.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
