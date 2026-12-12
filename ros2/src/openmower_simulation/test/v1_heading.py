#!/usr/bin/env python3
"""Verify signed-motion heading acquisition through the V1 bridge in the serial plant."""

import argparse
import json
import math
from pathlib import Path
import tempfile
import time

from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
import yaml

from mission_roundtrip import Scenario, prepare
from openmower_interfaces.msg import ActuatorCommand, GnssCourse, LocalizationStatus


def prove_heading(scenario):
    """Verify V1 heading from reverse travel without a dock pose reference."""
    source, data = prepare(scenario.work, scenario.firmware)
    config = yaml.safe_load(source.read_text())
    initial_yaw = 0.65
    config['nodes']['simulation'] = {'dock_yaw': initial_yaw}
    source.write_text(yaml.safe_dump(config))

    status = []
    wheel = []
    odom = []
    fix = []
    course = []
    imu = []
    local_gnss = []
    node = scenario.node
    observations = (
        (LocalizationStatus, 'localization/status', status),
        (TwistStamped, 'hardware/twist', wheel),
        (Odometry, 'odom', odom),
        (NavSatFix, 'hardware/fix', fix),
        (GnssCourse, 'hardware/gnss_course', course),
        (Imu, 'hardware/imu', imu),
        (PoseWithCovarianceStamped, 'hardware/gnss_local', local_gnss),
    )
    for message, topic, samples in observations:
        node.create_subscription(message, topic, samples.append, qos_profile_sensor_data)

    def record(stage):
        """Save observation counts and the latest values for a test stage."""
        latest = {
            topic: (len(samples), samples[-1] if samples else None) for _, topic, samples in observations
        }
        latest['hardware/status'] = (scenario.observed_counts.get('hardware', 0), scenario.hardware)
        latest['localization/pose'] = (scenario.observed_counts.get('pose', 0), scenario.pose)
        stamp = node.get_clock().now().nanoseconds
        report = {'stage': stage, 'nodes': sorted(node.get_node_names()), 'topics': {}}
        for topic, (count, sample) in latest.items():
            row = {
                'count': count,
                'publishers': [
                    {'node': info.node_name, 'namespace': info.node_namespace}
                    for info in node.get_publishers_info_by_topic('/' + topic)
                ],
            }
            if sample is not None:
                header = sample.header
                observed = header.stamp.sec * 10**9 + header.stamp.nanosec
                row.update(stamp_ns=observed, age_ms=round((stamp - observed) / 10**6, 1),
                           frame_id=header.frame_id)
            report['topics'][topic] = row
        if status:
            sample = status[-1]
            report['localization'] = {
                key: getattr(sample, key) for key in
                ('position_valid', 'heading_valid', 'odometry_valid', 'dock_pose_valid', 'gnss_enabled', 'fault_code')
            }
        if scenario.hardware:
            report['hardware'] = {
                key: getattr(scenario.hardware, key) for key in ('profile', 'online', 'drive_ready', 'dock_contact')
            }
        if fix:
            sample = fix[-1]
            report['fix'] = {'status': sample.status.status, 'covariance_type': sample.position_covariance_type,
                             'horizontal_variance': float(sample.position_covariance[0])}
        (scenario.work / f'{stage}-observations.json').write_text(json.dumps(report, indent=2) + '\n')
        return report

    def wait(test, what, timeout):
        """Capture diagnostics if the expected sensor evidence does not arrive."""
        try:
            scenario.wait(test, what, timeout=timeout)
        except RuntimeError as error:
            report = record('failed')
            counts = {topic: row['count'] for topic, row in report['topics'].items()}
            raise RuntimeError(
                f'{what} failed. Received {counts}. Localization {report.get("localization")}. '
                f'Hardware {report.get("hardware")}. See {scenario.work / "failed-observations.json"}.'
            ) from error

    # This fixture starts the production hardware adapter and estimator with
    # no mission, so the estimator receives no dock heading reference.
    scenario.launch('bringup', [
        'ros2', 'launch', 'openmower_bringup', 'mower.launch.py', f'config:={source}', f'data_dir:={data}',
        'start_mission:=false', 'start_gateway:=false', 'start_diagnostics:=false',
        'simulation_firmware:=v1', f'v1_bridge_binary:={scenario.bridge}',
    ])
    wait(
        lambda: scenario.hardware and scenario.hardware.online and scenario.hardware.drive_ready and
        scenario.pose and status and status[-1].position_valid and status[-1].odometry_valid and odom and wheel and fix,
        'V1 UBX fix, calibrated encoder feedback and local odometry', timeout=30,
    )
    record('stationary')
    assert scenario.hardware.profile == 'v1' and scenario.hardware.dock_contact
    assert fix[-1].status.status == NavSatStatus.STATUS_GBAS_FIX
    assert not status[-1].heading_valid and not status[-1].dock_pose_valid
    assert not node.get_publishers_info_by_topic('localization/dock_reference')

    command = node.create_publisher(ActuatorCommand, 'hardware/command', 1)
    session_id = scenario.hardware.session_id
    observation_begin = len(status)
    odom_begin = len(odom)
    sequence = 0
    driving = True
    drive_until = time.monotonic() + 6

    def send():
        """Publish a fresh, sequenced permit for the simulated reverse maneuver."""
        nonlocal sequence
        sequence += 1
        permit = ActuatorCommand(session_id=session_id, sequence=sequence)
        permit.header.stamp = node.get_clock().now().to_msg()
        permit.header.frame_id = 'base_link'
        permit.enable_drive = driving and time.monotonic() < drive_until
        permit.twist.linear.x = -0.22 if permit.enable_drive else 0.0
        command.publish(permit)

    timer = node.create_timer(0.05, send)
    try:
        wait(
            lambda: status[-1].heading_valid and not scenario.hardware.dock_contact
            and wheel[-1].twist.linear.x < -0.1 and course and course[-1].speed_mps >= 0.1
            and any(row.header.stamp == course[-1].header.stamp for row in fix[-3:]),
            'heading from reverse encoder motion and measured UBX course', timeout=6,
        )
        assert 0 < course[-1].variance_rad2 < 0.06
        # A quarter-meter GNSS position baseline has not been reached yet.
        p = scenario.pose.pose.pose.position
        assert math.hypot(p.x, p.y) < 0.25
        q = scenario.pose.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        assert abs(math.remainder(yaw - initial_yaw, 2 * math.pi)) < 0.12, yaw
        wait(
            lambda: scenario.pose.pose.pose.position.x < -0.4 and scenario.pose.pose.pose.position.y < -0.2,
            'measured reverse displacement along the acquired heading', timeout=4,
        )
        assert len(odom) - odom_begin > 10
        assert all(sample.odometry_valid and not sample.dock_pose_valid for sample in status[observation_begin:])
        assert not local_gnss
    finally:
        driving = False
        for _ in range(3):
            send()
        node.destroy_timer(timer)

    wait(lambda: abs(wheel[-1].twist.linear.x) < 0.01 and abs(wheel[-1].twist.angular.z) < 0.03,
         'measured encoder stop', timeout=4)
    record('stopped')
    print(f'V1 acquired {yaw:.3f} rad from signed reverse encoders and measured UBX course with continuous odometry.')


def main():
    """Run the V1 bridge and retain evidence of heading acquisition."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--artifacts', type=Path, required=True)
    parser.add_argument('--bridge', default='openmower-v1-bridge')
    args = parser.parse_args()
    args.artifacts.mkdir(parents=True, exist_ok=True)
    work = Path(tempfile.mkdtemp(prefix='v1-heading-', dir=args.artifacts))
    print(f'Heading acquisition artifacts in {work}', flush=True)
    rclpy.init()
    scenario = Scenario(work, 'v1', args.bridge, 'fast')
    try:
        prove_heading(scenario)
    finally:
        for child in reversed(scenario.children.copy()):
            scenario.stop(child)
        scenario.node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
