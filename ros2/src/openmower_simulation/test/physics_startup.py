#!/usr/bin/env python3
"""The mower world owns ROS time and external odometry reports actual samples."""

import argparse
from contextlib import contextmanager
import os
from pathlib import Path
import signal
import subprocess
import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock

from ros_process import interrupt_process, start_process


#: Bridge configuration for a second publisher on Gazebo's global clock topic.
COMPETITOR = '''\
- ros_topic_name: /fixture/ignored_clock
  gz_topic_name: /clock
  ros_type_name: rosgraph_msgs/msg/Clock
  gz_type_name: gz.msgs.Clock
  direction: ROS_TO_GZ
'''


def timestamp(stamp):
    """Convert a clock sample to integer nanoseconds."""
    return stamp.sec * 1_000_000_000 + stamp.nanosec


@contextmanager
def running(log_path, *command):
    """Log a child process, check that it stays alive and stop it on exit."""
    with log_path.open('w') as log:
        process = start_process(command, log)
        try:
            yield process
            assert process.poll() is None, f'{command[0]} exited during startup; see {log_path}'
        finally:
            if process.poll() is None:
                interrupt_process(process)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=5)


class Probe:
    """Compare simulation time with received observations during physics startup."""

    def __init__(self):
        """Monitor startup timing and inject a competing clock source."""
        self.node = rclpy.create_node('physics_startup_probe')
        self.clock = []
        self.truth = []
        self.sensor_stamps = set()
        self.node.create_subscription(Clock, '/clock', lambda msg: self.clock.append(timestamp(msg.clock)),
                                      QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.node.create_subscription(Odometry, '/simulation/observed_odom',
                                      lambda msg: self.truth.append(timestamp(msg.header.stamp)), 10)
        self.node.create_subscription(Odometry, '/simulation/pose_sensor',
                                      lambda msg: self.sensor_stamps.add(timestamp(msg.header.stamp)), 10)
        self.competing = self.node.create_publisher(Clock, '/fixture/ignored_clock', 10)
        marker = Clock()
        marker.clock.sec = 40_000
        self.node.create_timer(0.04, lambda: self.competing.publish(marker))

    def until(self, description, predicate, timeout):
        """Wait for a clock or sensor condition and report recent timestamps on failure."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if predicate():
                return
        raise AssertionError(f'No {description}. Last ROS times {self.clock[-3:]}, physics stamps {self.truth[-3:]}')


def advertised_competitor():
    """Check that Gazebo can see the competing clock publisher."""
    publishers = subprocess.run(['gz', 'topic', '-i', '-t', '/clock'], capture_output=True, text=True, timeout=3)
    return publishers.returncode == 0 and 'gz.msgs.Clock' in publishers.stdout and 'tcp://' in publishers.stdout


def run(artifacts):
    """Exercise world clock selection while another global clock is present."""
    yaml = artifacts / 'competitor.yaml'
    yaml.write_text(COMPETITOR)
    probe = Probe()
    try:
        with running(artifacts / 'competitor.log', 'ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
                     '--ros-args', '-p', f'config_file:={yaml}'):
            probe.until('competing Gazebo /clock publisher', advertised_competitor, 15)
            with running(artifacts / 'cold_emulator.log', 'ros2', 'run', 'openmower_simulation', 'wire_emulator',
                         '--ros-args', '-p', 'plant_backend:=gazebo'):
                probe.until('cold emulator publisher discovery', lambda: probe.node.count_publishers(
                    '/simulation/observed_odom') == 1, 8)
                start = time.monotonic()
                probe.until('cold-start observation window', lambda: time.monotonic() - start > 0.6, 2)
                assert not probe.truth, 'the emulator emitted default odometry before physics was running'
            with running(artifacts / 'world.log', 'ros2', 'launch', 'openmower_simulation', 'plant.launch.py',
                         'plant_backend:=gazebo'):
                probe.until('world clock and actual physics samples',
                            lambda: len(set(probe.clock)) >= 3 and len(probe.sensor_stamps.intersection(probe.truth)) >= 3,
                            22)
                assert all(0 <= stamp < 60_000_000_000 for stamp in probe.clock), probe.clock[:5]
                assert all(0 < stamp < 60_000_000_000 for stamp in probe.truth), probe.truth[:5]
                assert all(new > old for old, new in zip(probe.truth, probe.truth[1:])), probe.truth[:5]
                assert abs(probe.clock[-1] - probe.truth[-1]) < 500_000_000
                print('Gazebo startup used the mower world clock and reported advancing measured odometry.')
    finally:
        probe.node.destroy_node()


def main():
    """Set up ROS and collect the physics startup logs."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--artifacts', type=Path, required=True)
    args = parser.parse_args()
    args.artifacts.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    try:
        run(args.artifacts)
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
