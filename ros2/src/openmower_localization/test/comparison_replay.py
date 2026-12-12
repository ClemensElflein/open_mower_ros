"""Score both installed estimators against the same deterministic virtual receiver."""

import argparse
import json
import math
from pathlib import Path
import signal
import statistics
import subprocess
import time

from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


def main():
    """Compare position errors for two estimators using the same timed sensor sequence."""
    parser = argparse.ArgumentParser()
    parser.add_argument("--artifacts", type=Path, required=True)
    opts = parser.parse_args()
    opts.artifacts.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    n = rclpy.create_node("comparison_observer")
    values, errors = {}, {"reference": [], "robot_localization": []}
    for key, kind, topic in [
        ("reference", PoseWithCovarianceStamped, "localization/pose"),
        ("robot_localization", Odometry, "localization/comparison/pose"),
    ]:
        n.create_subscription(kind, topic, lambda m, k=key: values.update({k: m}), 5)
    wheel = n.create_publisher(TwistStamped, "hardware/twist", qos_profile_sensor_data)
    imu = n.create_publisher(Imu, "hardware/imu", qos_profile_sensor_data)
    fix = n.create_publisher(PoseWithCovarianceStamped, "hardware/gnss_local", qos_profile_sensor_data)
    args = [
        [
            "ros2",
            "run",
            "openmower_localization",
            "reference_node",
            "--ros-args",
            "-p",
            "comparison_inputs:=true",
            "-p",
            "local_cartesian:=true",
        ],
        ["ros2", "launch", "openmower_localization", "comparison.launch.py"],
    ]
    processes = []
    try:
        for name, command in zip(("reference", "candidate"), args):
            with (opts.artifacts / (name + ".log")).open("wb") as log:
                processes.append(
                    subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                )
        # Sensor time is independent of callbacks and left unchanged by either estimator.
        start = time.monotonic()
        x0 = 0.0
        for duration, speed in [(3.5, 0.0), (3.0, 0.35), (1.0, 0.0), (2.0, -0.25)]:
            phase = time.monotonic()
            while (dt := time.monotonic() - phase) < duration:
                assert all(p.poll() is None for p in processes), "An estimator stopped during replay"
                x = x0 + speed * dt
                stamp = n.get_clock().now().to_msg()
                t = TwistStamped()
                t.header.stamp = stamp
                t.header.frame_id = "base_link"
                t.twist.linear.x = speed
                gyro = Imu()
                gyro.header = t.header
                gyro.orientation_covariance[0] = -1.0
                gyro.angular_velocity_covariance[8] = 0.0001
                gps = PoseWithCovarianceStamped()
                gps.header.stamp = stamp
                gps.header.frame_id = "map"
                gps.pose.pose.position.x = x + 0.006 * math.sin(11 * dt)
                gps.pose.pose.orientation.w = 1.0
                gps.pose.covariance[0] = gps.pose.covariance[7] = 0.0004
                gps.pose.covariance[35] = 0.001
                wheel.publish(t)
                imu.publish(gyro)
                fix.publish(gps)
                tick = time.monotonic() + 0.025
                while time.monotonic() < tick:
                    rclpy.spin_once(n, timeout_sec=0.005)
                if time.monotonic() - start > 4:
                    for key, obs in values.items():
                        pos = obs.pose.pose.position
                        errors[key].append(math.hypot(pos.x - x, pos.y))
            x0 += speed * duration
        result = {}
        for key, samples in errors.items():
            assert len(samples) > 50, f"Missing {key} estimates"
            p95 = statistics.quantiles(samples, n=20)[18]
            result[key] = {
                "samples": len(samples),
                "p95_xy_m": round(p95, 4),
                "max_xy_m": round(max(samples), 4),
            }
            assert p95 < 0.20, f"{key} synthetic straight-line error {p95:.2f} m"
        (opts.artifacts / "errors.json").write_text(json.dumps(result, indent=2) + "\n")
        print(json.dumps(result))
    finally:
        import os

        for process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
        for process in processes:
            try:
                process.wait(timeout=6)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
