"""Editable vector map, Nav2 static grid and ephemeral approach overlay."""

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from openmower_interfaces.srv import GetMap, SaveMap
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from shapely.errors import GEOSException
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .geometry import approach_obstacle, rasterize, validate_changed_geometry
from .storage import EMPTY_MAP, MapStore, RevisionConflict, encode_map, parse_json, selected_dock


#: Storage and geometry failures that the server reports to clients or logs locally.
MAP_ERRORS = (ValueError, OSError, TypeError, OverflowError, GEOSException)


class MapServer(Node):
    """Expose revisioned map edits and publish latched navigation, vector and dock data."""

    def __init__(self):
        """Set up map endpoints and publish the initial snapshot or a blocked grid."""
        super().__init__('openmower_map')
        self.store = MapStore(self.declare_parameter('path', 'map.json').value)
        self.resolution = self.declare_parameter('resolution', 0.05).value
        self.frame = self.declare_parameter('frame_id', 'map').value
        if not self.frame:
            raise ValueError('map frame_id must be set')
        self.blocked = rasterize(EMPTY_MAP, self.resolution)
        self.overlay = None
        self.issue = ''
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.grid = self.create_publisher(OccupancyGrid, 'map', latched)
        self.vector = self.create_publisher(String, 'map/json', latched)
        self.dock = self.create_publisher(PoseStamped, 'map/selected_dock', latched)
        self.create_service(GetMap, 'map/get', self.get_map)
        self.create_service(SaveMap, 'map/save', self.save_map)
        self.create_subscription(PoseStamped, 'map/approach_obstacle', self.set_overlay, 10)
        self.create_service(Trigger, 'map/clear_approach_obstacle', self.clear_overlay)
        self.refresh()

    def publish_grid(self, raster):
        """Publish row-major occupancy values with the raster origin and map resolution."""
        message = OccupancyGrid()
        message.header.frame_id = self.frame
        message.header.stamp = self.get_clock().now().to_msg()
        message.info.map_load_time = message.header.stamp
        message.info.resolution = self.resolution
        message.info.width = raster.width
        message.info.height = raster.height
        message.info.origin.position.x = raster.x
        message.info.origin.position.y = raster.y
        message.info.origin.orientation.w = 1.0
        message.data = raster.cells.ravel().tolist()
        self.grid.publish(message)

    def publish_snapshot(self, document, raster):
        """Publish matching grid and vector data, clearing the dock pose if none is saved."""
        self.publish_grid(raster)
        self.vector.publish(String(data=encode_map(document)))
        station = selected_dock(document)
        pose = PoseStamped()
        if station is not None:
            pose.header.frame_id = self.frame
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position.x = float(station['position']['x'])
            pose.pose.position.y = float(station['position']['y'])
            pose.pose.orientation.z = math.sin(station['heading'] / 2.0)
            pose.pose.orientation.w = math.cos(station['heading'] / 2.0)
        self.dock.publish(pose)
        self.issue = '; '.join(raster.diagnostics)
        if self.issue:
            self.get_logger().warning(self.issue)

    def refresh(self):
        """Reload the saved map and block navigation on a read or rasterization failure."""
        try:
            document, _ = self.store.read()
        except MAP_ERRORS as error:
            self.publish_grid(self.blocked)
            self.vector.publish(String())
            self.dock.publish(PoseStamped())
            self.issue = f'Cannot read map: {error}'
            self.get_logger().error(self.issue)
            return
        try:
            self.publish_snapshot(document, rasterize(document, self.resolution, self.overlay))
        except MAP_ERRORS as error:
            self.publish_snapshot(document, self.blocked)
            self.issue = f'Navigation map unavailable: {error}'
            self.get_logger().error(self.issue)

    def get_map(self, _request, response):
        """Return the current vector document, revision and any navigation warnings."""
        try:
            document, response.revision = self.store.read()
            response.map_json = encode_map(document)
            response.success = True
            response.reason = self.issue
        except MAP_ERRORS as error:
            response.reason = f'Cannot read map: {error}'
        return response

    def save_map(self, request, response):
        """Commit a revision-checked edit and publish the validated snapshot on success."""
        raster = None

        def validate(proposed, previous):
            """Check changed features and prepare the proposed grid while holding the map lock."""
            nonlocal raster
            validate_changed_geometry(proposed, previous)
            raster = rasterize(proposed, self.resolution, self.overlay)

        try:
            document = parse_json(request.map_json)
            response.revision = self.store.save(document, request.expected_revision, validate)
        except RevisionConflict as error:
            response.revision = error.revision
            response.reason = str(error)
        except MAP_ERRORS as error:
            response.reason = f'Map save failed: {error}'
            if isinstance(error, OSError):
                self.refresh()
            try:
                _, response.revision = self.store.read()
            except MAP_ERRORS:
                pass
        else:
            self.publish_snapshot(document, raster)
            response.success = True
            response.reason = self.issue
        return response

    def set_overlay(self, message):
        """Update the temporary approach obstacle from a valid map-frame pose."""
        p = message.pose.position
        q = message.pose.orientation
        if (message.header.frame_id != self.frame or
                not all(math.isfinite(value) for value in (p.x, p.y, q.x, q.y, q.z, q.w)) or
                abs(math.hypot(q.x, q.y, q.z, q.w) - 1.0) > 0.01):
            self.get_logger().warning('Approach obstacle requires a finite pose in the map frame')
            return
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.overlay = approach_obstacle(p.x, p.y, yaw)
        self.refresh()

    def clear_overlay(self, _request, response):
        """Remove any temporary obstacle and republish the saved navigation map."""
        if self.overlay is not None:
            self.overlay = None
            self.refresh()
        response.success = True
        return response


def main():
    """Serve map requests until ROS shutdown and release the node."""
    rclpy.init()
    node = MapServer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
