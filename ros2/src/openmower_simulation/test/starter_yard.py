#!/usr/bin/env python3
"""Verify that the default Gazebo yard and the saved map share a physical dock."""

import argparse
from itertools import batched
import json
import math
from pathlib import Path
import tempfile
import time
from urllib.parse import unquote
from xml.etree import ElementTree as ET

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from openmower_interfaces.msg import HardwareStatus
from openmower_interfaces.srv import DisplaceSimulation
from openmower_map.geometry import active_shapes
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from shapely.geometry import Polygon
from shapely.ops import unary_union
from std_srvs.srv import Trigger

from physics_startup import running, timestamp
from ros_process import check_launch_log


def planar_pose(pose):
    q = pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return pose.position.x, pose.position.y, yaw


def close_to(observed, expected, tolerance):
    return (math.dist(observed[:2], expected[:2]) < tolerance
            and abs(math.remainder(observed[2] - expected[2], math.tau)) < tolerance)


def mesh_top(mesh):
    vertices = []
    for line in mesh.read_text().splitlines():
        fields = line.split()
        if fields and fields[0] == 'vertex':
            vertices.append(tuple(map(float, fields[1:])))
    height = max(point[2] for point in vertices)
    faces = [Polygon([point[:2] for point in face]) for face in batched(vertices, 3)
             if all(point[2] == height for point in face)]
    return unary_union(faces)


def verify_visuals(data, document):
    world_path, = data.glob('run/gazebo-yard-*/mower_yard.sdf')
    world = ET.parse(world_path).getroot().find('world')
    drive, obstacles = active_shapes(document, [])
    occupied = unary_union(obstacles)
    mow = {'areas': [area for area in document['areas'] if area['properties'].get('type') == 'mow']}
    lawn = unary_union(active_shapes(mow, [])[0]).difference(occupied)
    access = unary_union(drive).difference(occupied.union(lawn))
    for name, expected in (('mowing_areas', lawn), ('access_areas', access), ('map_obstacles', occupied)):
        model = world.find(f"model[@name='{name}']/link[@name='geometry']")
        assert model is not None, f'Missing {name} model in {world_path}'
        uri = model.findtext('visual/geometry/mesh/uri')
        assert uri, f'Missing display mesh for {name}'
        path = Path(unquote(uri.removeprefix('file://')))
        visible = mesh_top(world_path.parent / path)
        difference = visible.symmetric_difference(expected).area
        assert difference < 1e-5, f'{name} differs from the saved geometry by {difference:.8g} m²'
        assert model.findtext('collision/geometry/mesh/uri') == (uri if name == 'map_obstacles' else None)
    assert world.find("model[@name='flower_bed']") is None

    mower = world.find("model[@name='mower']")
    diff_drive = mower.find("plugin[@name='gz::sim::systems::DiffDrive']")
    for side in ('left', 'right'):
        drive_joint = diff_drive.findtext(f'{side}_joint')
        assert mower.findtext(f"joint[@name='{drive_joint}']/child") == f'{side}_wheel'
        wheel = mower.find(f"link[@name='{side}_caster_wheel']")
        assert wheel.find('collision/geometry/cylinder') is not None
        assert wheel.find('visual/geometry/cylinder') is not None
        fork = f'{side}_caster_fork'
        caster_x = float(mower.findtext(f"link[@name='{fork}']/pose").split()[0])
        driven_x = float(mower.findtext(f"link[@name='{side}_wheel']/pose").split()[0])
        assert caster_x > driven_x
        for joint, parent, child, axis in (('swivel', 'chassis', fork, '0 0 1'),
                                           ('axle', fork, wheel.attrib['name'], '0 1 0')):
            element = mower.find(f"joint[@name='{side}_caster_{joint}'][@type='revolute']")
            assert (element.findtext('parent'), element.findtext('child'), element.findtext('axis/xyz')) == (
                parent, child, axis)


class Probe:
    def __init__(self):
        self.node = rclpy.create_node('starter_yard_probe')
        self.dock = self.odom = self.hardware = None
        self.pose_sensor = self.wheel_odom = None
        self.node.create_subscription(PoseStamped, '/map/selected_dock', self.observe_dock,
                                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.node.create_subscription(Odometry, '/simulation/observed_odom',
                                      lambda msg: setattr(self, 'odom', planar_pose(msg.pose.pose)), 10)
        self.node.create_subscription(Odometry, '/simulation/pose_sensor',
                                      lambda msg: setattr(self, 'pose_sensor', msg), 10)
        self.node.create_subscription(Odometry, '/simulation/odom',
                                      lambda msg: setattr(self, 'wheel_odom', msg), 10)
        self.node.create_subscription(HardwareStatus, '/hardware/status',
                                      lambda msg: setattr(self, 'hardware', msg), qos_profile_sensor_data)
        self.displace = self.node.create_client(DisplaceSimulation, '/simulation/displace')
        self.reset = self.node.create_client(Trigger, '/simulation/move_to_dock')
        self.navigation = self.node.create_client(Trigger, '/lifecycle_manager_navigation/is_active')

    def observe_dock(self, msg):
        if msg.header.frame_id == 'map':
            self.dock = planar_pose(msg.pose)

    def until(self, description, predicate, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if predicate():
                return
        raise AssertionError(f'No {description}. Map dock {self.dock}, measured odometry {self.odom}, '
                             f'hardware online {self.hardware and self.hardware.online}, '
                             f'charge contact {self.hardware and self.hardware.dock_contact}')

    def call(self, client, request, name):
        self.until(f'{name} service', client.service_is_ready, 5)
        future = client.call_async(request)
        self.until(f'{name} response', future.done, 5)
        response = future.result()
        assert response.success, response.message

    def charging_at(self, expected):
        return (self.odom and close_to(self.odom, expected, 0.06) and self.hardware and self.hardware.online
                and self.hardware.dock_contact and self.hardware.charging)

    def wait_for_navigation(self):
        self.until('navigation manager', self.navigation.service_is_ready, 15)
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline:
            reply = self.navigation.call_async(Trigger.Request())
            self.until('navigation readiness response', reply.done, 5)
            if reply.result().success:
                return
            time.sleep(0.1)
        raise AssertionError('Nav2 did not activate at the recorded dock')

    def parked_at(self, expected, after):
        if not self.charging_at(expected) or not self.odometry_frames_at(expected):
            return False
        for sample in (self.pose_sensor, self.wheel_odom):
            twist = sample.twist.twist
            if not (timestamp(sample.header.stamp) > after and math.hypot(twist.linear.x, twist.linear.y) < 0.015
                    and abs(twist.angular.z) < 0.03):
                return False
        return timestamp(self.hardware.header.stamp) > after

    def odometry_frames_at(self, expected):
        if self.pose_sensor is None or self.wheel_odom is None:
            return False
        pose_frames = (self.pose_sensor.header.frame_id, self.pose_sensor.child_frame_id)
        assert pose_frames == ('simulation_world', 'simulation_chassis'), pose_frames
        wheel_frames = (self.wheel_odom.header.frame_id, self.wheel_odom.child_frame_id)
        assert wheel_frames == ('simulation_wheel_odom', 'simulation_wheel_chassis'), wheel_frames
        return (close_to(planar_pose(self.pose_sensor.pose.pose), expected, 0.06)
                and close_to(planar_pose(self.wheel_odom.pose.pose), (0.0, 0.0, 0.0), 0.06))


def run(artifacts, source_map, firmware):
    raw_map = source_map.read_bytes()
    document = json.loads(raw_map)
    dock = document['docking_stations'][0]
    expected = dock['position']['x'], dock['position']['y'], dock['heading']
    data = Path(tempfile.mkdtemp(prefix='data-', dir=artifacts)).resolve()
    probe = Probe()
    try:
        with running(artifacts / 'bringup.log', 'ros2', 'launch', 'openmower_bringup', 'mower.launch.py',
                     'plant_backend:=gazebo', f'simulation_firmware:={firmware}', f'data_dir:={data}',
                     'start_mission:=false', 'start_gateway:=false', 'start_diagnostics:=false'):
            probe.until('published map and physical charger at the saved dock',
                        lambda: probe.dock and close_to(probe.dock, expected, 1e-6)
                        and probe.charging_at(expected), 45)
            probe.until('world pose and startup-relative wheel odometry at the saved dock',
                        lambda: probe.odometry_frames_at(expected), 5)
            assert (data / 'map.json').read_bytes() == raw_map, 'Starter seeding changed the recorded map'
            verify_visuals(data, document)
            probe.wait_for_navigation()

            dx, dy = -0.5 * math.cos(expected[2]), -0.5 * math.sin(expected[2])
            target = probe.odom[0] + dx, probe.odom[1] + dy, probe.odom[2] + 0.15
            probe.call(probe.displace, DisplaceSimulation.Request(dx=dx, dy=dy, dheading=0.15), 'displace')
            probe.until('displaced chassis and open charger contact',
                        lambda: close_to(probe.odom, target, 0.06) and not probe.hardware.dock_contact
                        and not probe.hardware.charging, 8)
            wheel_stamp = timestamp(probe.wheel_odom.header.stamp)
            probe.until('displaced world pose and stationary wheel odometry',
                        lambda: probe.odometry_frames_at(target)
                        and timestamp(probe.wheel_odom.header.stamp) > wheel_stamp, 5)
            probe.call(probe.reset, Trigger.Request(), 'move to dock')
            probe.until('re-docked chassis and measured charging', lambda: probe.charging_at(expected), 8)
            # Contact can close before the caster wheels and body settle after placement.
            settle_after = timestamp(probe.pose_sensor.header.stamp) + 500_000_000
            probe.until('stationary chassis, wheels and fresh charging after placement',
                        lambda: probe.parked_at(expected, settle_after), 5)
        check_launch_log(artifacts / 'bringup.log')
        print(f'{firmware}: chassis and charger agree with the recorded dock {expected}')
    finally:
        probe.node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--artifacts', type=Path, required=True)
    parser.add_argument('--source-map', type=Path, required=True)
    parser.add_argument('--firmware', required=True, choices=('v1', 'v2'))
    args = parser.parse_args()
    args.artifacts.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    try:
        run(args.artifacts, args.source_map, args.firmware)
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
