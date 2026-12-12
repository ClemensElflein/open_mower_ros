"""Exercise the vector map, DDS coverage provider and local Nav2 plant."""

import argparse
from contextlib import ExitStack, contextmanager
import json
import math
import os
from pathlib import Path as FilePath
import signal
import subprocess
import time

import yaml

import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point32, PoseStamped, TransformStamped, TwistStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import (
    BackUp, ComputePathThroughPoses, ComputePathToPose, DockRobot, DriveOnHeading,
    FollowPath, NavigateToPose, Spin, UndockRobot,
)
from nav2_msgs.msg import Costmap
from nav2_msgs.srv import ManageLifecycleNodes
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from openmower_interfaces.action import PlanCoverage
from openmower_interfaces.msg import HardwareStatus
from openmower_interfaces.srv import GetMap, SaveMap
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from transit_progress import verify_transit_progress


#: Outer boundary of the rectangular navigation yard in meters.
OUTLINE = [(0.0, 0.0), (12.0, 0.0), (12.0, 10.0), (0.0, 10.0)]
#: Excluded rectangle that the planned route must avoid.
HOLE = [(7.0, 4.0), (9.0, 4.0), (9.0, 6.0), (7.0, 6.0)]
#: Reference chassis polygon for the costmap parameter checks.
STOCK_FOOTPRINT = [[0.30, 0.22], [0.30, -0.22], [-0.30, -0.22], [-0.30, 0.22]]
#: Lifecycle servers required for the navigation smoke test.
NAVIGATION_NODES = ('planner_server', 'controller_server', 'behavior_server', 'bt_navigator', 'docking_server')
#: Expected action names and ROS types for the installed stack.
NAVIGATION_ACTIONS = {
    'compute_path_to_pose': ComputePathToPose,
    'compute_path_through_poses': ComputePathThroughPoses,
    'follow_path': FollowPath,
    'backup': BackUp,
    'drive_on_heading': DriveOnHeading,
    'spin': Spin,
    'navigate_to_pose': NavigateToPose,
    'dock_robot': DockRobot,
    'undock_robot': UndockRobot,
}


def area(identifier, kind, ring):
    """Build a typed map area from a test polygon."""
    return {'id': identifier, 'properties': {'type': kind}, 'outline': [{'x': x, 'y': y} for x, y in ring]}


class Plant(Node):
    """Integrate navigation commands and supply the resulting transforms and sensor data."""

    def __init__(self):
        """Connect the kinematic plant to velocity commands, transforms and hardware status."""
        super().__init__('navigation_smoke_plant')
        self.x, self.y, self.yaw = 2.0, 2.0, 0.0
        self.linear_response = self.angular_response = 1.0
        self.command = None
        self.command_time = 0.0
        self.recovery_commands = 0
        self.last = time.monotonic()
        self.dynamic_tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.static_tf.sendTransform(self.transform('map', 'odom', 0.0, 0.0, 0.0))
        self.odom = self.create_publisher(Odometry, 'odom', 10)
        self.hardware = self.create_publisher(HardwareStatus, 'hardware/status', 10)
        self.create_subscription(TwistStamped, 'cmd_vel', self.velocity, 10)
        self.create_subscription(TwistStamped, 'cmd_vel_recovery', self.recovery_velocity, 10)
        self.create_timer(0.02, self.step)

    def velocity(self, message):
        """Timestamp the most recent command so the plant can expire stale input."""
        self.command = message.twist
        self.command_time = time.monotonic()

    def recovery_velocity(self, message):
        """Count recovery commands separately before applying them to the plant."""
        self.recovery_commands += 1
        self.velocity(message)

    def transform(self, parent, child, x, y, yaw):
        """Create a stamped planar transform between the requested frames."""
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = parent
        transform.child_frame_id = child
        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.rotation.z = math.sin(yaw / 2.0)
        transform.transform.rotation.w = math.cos(yaw / 2.0)
        return transform

    def pose(self, x, y):
        """Build a navigation target at the given map coordinates."""
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = 'map'
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.w = 1.0
        return pose

    def step(self):
        """Integrate recent motion and publish the resulting odometry and hardware state."""
        now = time.monotonic()
        dt = min(now - self.last, 0.05)
        self.last = now
        forward = 0.0
        yaw_rate = 0.0
        if self.command is not None and now - self.command_time <= 0.2:
            forward = self.command.linear.x * self.linear_response
            yaw_rate = self.command.angular.z * self.angular_response
        self.yaw += dt * yaw_rate
        self.x += dt * forward * math.cos(self.yaw)
        self.y += dt * forward * math.sin(self.yaw)
        transform = self.transform('odom', 'base_link', self.x, self.y, self.yaw)
        self.dynamic_tf.sendTransform(transform)
        odom = Odometry(header=transform.header, child_frame_id='base_link')
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation = transform.transform.rotation
        odom.twist.twist.linear.x = forward
        odom.twist.twist.angular.z = yaw_rate
        self.odom.publish(odom)
        contact = self.x >= 4.52 and abs(self.y - 2.0) < 0.10
        status = HardwareStatus(session_id='smoke', online=True, dock_contact=contact, charging=contact)
        status.header.stamp = transform.header.stamp
        self.hardware.publish(status)

    def wait(self, future, timeout=10.0):
        """Spin until a ROS future completes or its deadline expires."""
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            raise TimeoutError('ROS request did not complete')
        return future.result()

    def call(self, service_type, name, request):
        """Use a temporary client to issue a bounded service request."""
        with rclpy_client(self, service_type, name) as client:
            assert client.wait_for_service(timeout_sec=15.0), name
            return self.wait(client.call_async(request))

    def action(self, action_type, name, request, timeout=30.0, feedback_callback=None):
        """Send a navigation goal and wait for its result within the test deadline."""
        client = ActionClient(self, action_type, name)
        try:
            assert client.wait_for_server(timeout_sec=10.0), name
            goal = self.wait(client.send_goal_async(request, feedback_callback=feedback_callback))
            assert goal.accepted, f'{name} rejected goal'
            result = self.wait(goal.get_result_async(), timeout)
            if result.status != GoalStatus.STATUS_SUCCEEDED:
                raise RuntimeError(f'{name} failed: {result.result}')
            return result.result
        finally:
            client.destroy()


class rclpy_client:
    """Scope a temporary service client to one navigation check."""

    def __init__(self, node, service_type, name):
        """Allocate a ROS service client owned by the supplied node."""
        self.node = node
        self.client = node.create_client(service_type, name)

    def __enter__(self):
        """Expose the client for the duration of a service check."""
        return self.client

    def __exit__(self, *_):
        """Release the client even when a service assertion fails."""
        self.node.destroy_client(self.client)


def assert_costmaps(node, namespace, footprint, padding, inflation):
    """Check each costmap's frame, footprint, padding and layer parameters."""
    wanted = ['footprint', 'footprint_padding', 'plugins', 'global_frame', 'robot_base_frame',
              'rolling_window', 'inflation_layer.inflation_radius']
    for index, (name, frame, rolling) in enumerate((('local_costmap', 'odom', True),
                                                     ('global_costmap', 'map', False))):
        path = f'{namespace}/{name}/{name}'
        configured = node.call(GetParameters, f'{path}/get_parameters', GetParameters.Request(names=wanted))
        shape, pad, plugins, global_frame, base_frame, rolling_window, radius = configured.values
        assert json.loads(shape.string_value) == footprint, (path, shape)
        assert math.isclose(pad.double_value, padding[index]), (path, pad)
        expected_plugins = ['static_layer', 'inflation_layer']
        if name == 'global_costmap':
            expected_plugins.insert(1, 'outline_approach')
        assert list(plugins.string_array_value) == expected_plugins, (path, plugins)
        assert global_frame.string_value == frame and base_frame.string_value == 'base_link', path
        assert rolling_window.bool_value == rolling, path
        assert math.isclose(radius.double_value, inflation[index]), (path, radius)
    print(f'Verified {namespace or "/"} costmap footprints, padding, frames and plugins', flush=True)


def assert_controller_costmap_policy(node):
    """Verify the collision and cost settings for each path controller."""
    settings = ('use_collision_detection', 'use_cost_regulated_linear_velocity_scaling')
    expected = {f'{controller}.{setting}': enabled
                for controller, enabled in (('FollowPath', True), ('DockPath', False))
                for setting in settings}
    params = node.call(GetParameters, 'controller_server/get_parameters',
                       GetParameters.Request(names=list(expected)))
    for (name, enabled), value in zip(expected.items(), params.values, strict=True):
        assert value.type == ParameterType.PARAMETER_BOOL and value.bool_value == enabled, (name, value)


@contextmanager
def navigation_launch(log_path, *arguments):
    """Capture navigation logs and stop the launch when the test leaves scope."""
    with log_path.open('wb') as log:
        command = ['ros2', 'launch', 'openmower_navigation', 'navigation.launch.py', *arguments]
        proc = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    observed = False
    try:
        yield
        observed = True
    finally:
        signalled = proc.poll() is None
        if signalled:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait(timeout=3)
        if observed:
            assert signalled and proc.returncode == 0, f'Navigation launch did not stop cleanly. See {log_path}.'
            assert '[navigation_host-1]: process has finished cleanly' in log_path.read_text(), log_path


def assert_lifecycle_state(node, client, expected):
    """Require the expected server state within a bounded discovery interval."""
    deadline = time.monotonic() + 10.0
    # Reserve the rest of the original request budget for one read-only retry.
    for attempt_budget in (2.0, 10.0):
        if time.monotonic() >= deadline:
            break
        pending = client.call_async(GetState.Request())
        timeout = max(0.0, min(attempt_budget, deadline - time.monotonic()))
        try:
            response = node.wait(pending, timeout=timeout)
        except TimeoutError:
            if pending.done():
                raise
            client.remove_pending_request(pending)
            continue
        state = response.current_state
        assert state.id == expected, (client.srv_name, expected, state)
        return
    raise TimeoutError(f'{client.srv_name} did not return its lifecycle state')


def verify_namespaced_costmaps(node):
    """Check namespaced costmaps before and after lifecycle transitions."""
    namespace = '/alternate_nav'
    footprint = [[0.34, 0.21], [0.34, -0.21], [-0.27, -0.21], [-0.27, 0.21]]
    padding, inflation = (0.023, 0.031), (0.67, 0.71)
    stock = FilePath(get_package_share_directory('openmower_navigation')) / 'config' / 'nav2.yaml'
    config = yaml.safe_load(stock.read_text())
    for name, pad, radius in zip(('local_costmap', 'global_costmap'), padding, inflation):
        params = config[name][name]['ros__parameters']
        params['footprint_padding'] = pad
        params['inflation_layer']['inflation_radius'] = radius
    params_file = FilePath('namespace-costmaps.yaml').resolve()
    params_file.write_text(yaml.safe_dump(config))
    with ExitStack() as stack:
        manager = stack.enter_context(rclpy_client(
            node, ManageLifecycleNodes, f'{namespace}/lifecycle_manager_navigation/manage_nodes'))
        states = [stack.enter_context(rclpy_client(node, GetState, f'{namespace}/{name}/get_state'))
                  for name in NAVIGATION_NODES]
        stack.enter_context(navigation_launch(
            FilePath('namespace-nav.log'), f'namespace:={namespace}', 'autostart:=false',
            f'params_file:={params_file}', f'footprint:={json.dumps(footprint)}'))

        for client in (manager, *states):
            assert client.wait_for_service(timeout_sec=15.0), client.srv_name

        def assert_states(expected):
            """Require all monitored lifecycle nodes to reach the same state."""
            for client in states:
                assert_lifecycle_state(node, client, expected)

        def transition(command, expected):
            """Request a managed lifecycle transition and verify the resulting states."""
            pending = manager.call_async(ManageLifecycleNodes.Request(command=command))
            try:
                response = node.wait(pending)
            except TimeoutError:
                manager.remove_pending_request(pending)
                # DDS can lose a reply after the manager completes the transition.
                # Verify the exact outcome without replaying the mutating request.
                assert_states(expected)
                print(f'{namespace} lifecycle command {command} reply timed out. '
                      'All five servers reached the requested state.', flush=True)
            else:
                assert response.success, (manager.srv_name, command, response)
                assert_states(expected)

        assert_states(State.PRIMARY_STATE_UNCONFIGURED)
        transition(ManageLifecycleNodes.Request.CONFIGURE, State.PRIMARY_STATE_INACTIVE)
        assert_costmaps(node, namespace, footprint, padding, inflation)
        transition(ManageLifecycleNodes.Request.CLEANUP, State.PRIMARY_STATE_UNCONFIGURED)


def spin_until(node, predicate, description, seconds=4):
    """Service plant callbacks until the named condition holds or times out."""
    deadline = time.monotonic() + seconds
    while not predicate():
        assert time.monotonic() < deadline, description
        rclpy.spin_once(node, timeout_sec=0.05)


def read_yard_grid(node):
    """Wait for the map server's retained occupancy grid."""
    maps = []
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    subscription = node.create_subscription(OccupancyGrid, 'map', maps.append, latched)
    try:
        spin_until(node, lambda: maps, 'No latched /map grid after saving the yard')
        grid = maps[-1]
    finally:
        node.destroy_subscription(subscription)
    info = grid.info
    assert grid.header.frame_id == 'map' and (info.width, info.height) == (280, 240), info
    assert math.isclose(info.resolution, 0.05, rel_tol=1e-6), info
    assert (info.origin.position.x, info.origin.position.y) == (-1.0, -1.0), info
    assert len(grid.data) == info.width * info.height, 'Incomplete yard occupancy grid on /map'
    return grid


def verify_outline_and_recovery(node):
    """Check the temporary outline layer and recovery control against the saved grid."""
    grid = read_yard_grid(node)
    cells = []
    applied = []
    subscription = node.create_subscription(Costmap, 'global_costmap/costmap_raw', cells.append, 1)
    acknowledged = node.create_subscription(PoseStamped, 'mission/outline_approach_applied', applied.append, 1)
    publisher = node.create_publisher(PoseStamped, 'mission/outline_approach', 1)

    def geometry(costmap):
        """Identify the frame and grid layout used for cell comparisons."""
        metadata = costmap.metadata
        return (costmap.header.frame_id, metadata.size_x, metadata.size_y, metadata.resolution,
                metadata.origin.position.x, metadata.origin.position.y)

    info = grid.info
    wanted = ('map', info.width, info.height, info.resolution, info.origin.position.x, info.origin.position.y)
    # Lifecycle activation can publish the default grid before StaticLayer receives /map.
    deadline = time.monotonic() + 10.0
    while True:
        observed = geometry(cells[-1]) if cells else None
        if observed == wanted:
            break
        if time.monotonic() >= deadline:
            raise TimeoutError(f'Nav2 did not load the saved yard grid. Expected {wanted}, observed {observed}')
        rclpy.spin_once(node, timeout_sec=0.05)

    def cell_index(x, y):
        """Convert a world coordinate to a row-major occupancy index."""
        column = math.floor((x - info.origin.position.x) / info.resolution)
        row = math.floor((y - info.origin.position.y) / info.resolution)
        assert 0 <= column < info.width and 0 <= row < info.height, (x, y, wanted)
        return row * info.width + column

    def cost_at(x, y):
        """Read the latest cost at the requested map coordinate."""
        costmap = cells[-1]
        assert geometry(costmap) == wanted, ('Global costmap geometry changed', geometry(costmap))
        assert len(costmap.data) == len(grid.data), 'Incomplete global costmap data'
        return costmap.data[cell_index(x, y)]

    assert grid.data[cell_index(8.0, 5.0)] == 100, 'The saved raster must contain the physical obstacle'
    assert grid.data[cell_index(4.65, 7.0)] == 0, 'The outline probe must start clear in the saved raster'
    assert len(cells[-1].data) == len(grid.data), 'Incomplete global costmap data'
    for index, (occupancy, cost) in enumerate(zip(grid.data, cells[-1].data)):
        assert (occupancy == 100 and cost == 254) or (occupancy == 0 and cost < 254), (
            f'Global costmap differs from /map at cell {divmod(index, info.width)}. Occupancy {occupancy}, cost {cost}'
        )
    print(f'Nav2 loaded the saved {info.width} x {info.height} yard grid with its physical obstacle', flush=True)

    spin_until(node, publisher.get_subscription_count, 'outline layer available')
    assert cost_at(4.65, 7.0) == 0, 'Outline probe did not start clear in the Nav2 costmap'
    heartbeat = node.create_timer(0.10, lambda: publisher.publish(node.pose(4.0, 7.0)))
    spin_until(node, lambda: applied and cost_at(4.65, 7.0) == 254, 'temporary outline cost and acknowledgment')
    assert cost_at(4.0, 7.0) < 253 and cost_at(3.35, 7.0) == 0, 'target and entry remain clear'
    node.destroy_timer(heartbeat)
    spin_until(node, lambda: cost_at(4.65, 7.0) == 0, 'old outline cost expired after lost publisher')
    assert cost_at(8.0, 5.0) == 254, 'Physical obstacle persists after the outline cost expires'
    node.destroy_subscription(subscription)
    node.destroy_subscription(acknowledged)
    node.destroy_publisher(publisher)

    start = node.x
    backward = BackUp.Goal(speed=0.08)
    backward.target.x = -0.18
    backward.time_allowance.sec = 5
    node.action(BackUp, 'backup', backward)
    assert node.x < start - 0.15 and node.recovery_commands > 0
    forward = DriveOnHeading.Goal(speed=0.08)
    forward.target.x = 0.18
    forward.time_allowance.sec = 5
    node.action(DriveOnHeading, 'drive_on_heading', forward)
    assert abs(node.x - start) < 0.05
    pivot = Spin.Goal(target_yaw=math.pi / 2)
    pivot.time_allowance.sec = 10
    node.action(Spin, 'spin', pivot)
    assert abs(node.yaw - math.pi / 2) < 0.15 and abs(node.x - start) < 0.05
    pivot.target_yaw = -node.yaw
    node.action(Spin, 'spin', pivot)
    assert abs(node.yaw) < 0.15

    node.x, node.y = 6.60, 5.0
    first = time.monotonic()
    spin_until(node, lambda: time.monotonic() - first > 0.35, 'updated pose beside the real obstacle')
    try:
        node.action(DriveOnHeading, 'drive_on_heading', forward)
    except RuntimeError as error:
        assert f'error_code={DriveOnHeading.Result.COLLISION_AHEAD}' in str(error), error
    else:
        raise AssertionError('The real Nav2 footprint drove through the obstacle')
    assert node.x < 6.72
    node.x, node.y = start, 2.0
    first = time.monotonic()
    spin_until(node, lambda: time.monotonic() - first > 0.35, 'restore open test pose')
    print('Verified temporary costmap overlay, leased recovery velocity and real footprint collision rejection', flush=True)


def smoke(node, provider, coverage_only=False):
    """Qualify map and coverage services and optionally exercise navigation."""
    original = node.call(GetMap, 'map/get', GetMap.Request())
    assert original.success, original.reason
    document = {'areas': [area('yard', 'mow', OUTLINE), area('hazard', 'obstacle', HOLE)],
                'docking_stations': [], 'test_metadata': 'must survive'}
    saved = node.call(SaveMap, 'map/save', SaveMap.Request(expected_revision=original.revision,
                                                          map_json=json.dumps(document)))
    assert saved.success, saved.reason
    readback = node.call(GetMap, 'map/get', GetMap.Request())
    assert readback.revision == saved.revision and json.loads(readback.map_json) == document

    goal = PlanCoverage.Goal(map_revision=saved.revision, area_id='yard', fill_type=0, angle=0.1,
                             distance=0.2, allow_pivot=True, cut_width=0.22, clearance_radius=0.38)
    goal.header.frame_id = 'map'
    goal.outline.points = [Point32(x=x, y=y, z=0.0) for x, y in OUTLINE]
    if provider == 'fields2cover':
        goal.min_turn_radius = 0.6
        try:
            node.action(PlanCoverage, 'coverage/plan', goal)
        except RuntimeError as error:
            if 'no minimum turn radius' not in str(error):
                raise
        else:
            raise AssertionError('Fields2Cover trial accepted a turn radius requiring unqualified transit')
        goal.min_turn_radius = 0.0
    result = node.action(PlanCoverage, 'coverage/plan', goal)
    assert result.success and result.plan_id.startswith('plan:') and result.provider == provider
    if provider == 'fields2cover':
        assert result.provider_version.startswith('2.1.1/')
        assert all(segment.kind == segment.CUT and segment.outline_classification == segment.INFILL
                   for segment in result.segments)
    assert len(result.segments) >= 10
    goal.preview_only = True
    preview = node.action(PlanCoverage, 'coverage/plan', goal)
    assert preview.plan_id == result.plan_id.replace('plan:', 'preview:')
    print(f'Validated {len(result.segments)} segments from {provider} and the preview digest', flush=True)
    if coverage_only:
        return

    deadline = time.monotonic() + 30.0
    for name in NAVIGATION_NODES:
        while True:
            state = node.call(GetState, f'{name}/get_state', GetState.Request()).current_state
            if state.label == 'active':
                break
            if time.monotonic() >= deadline:
                raise TimeoutError(f'{name} still in lifecycle state {state.label}')
            rclpy.spin_once(node, timeout_sec=0.1)

    clients = {name: ActionClient(node, kind, name) for name, kind in NAVIGATION_ACTIONS.items()}
    try:
        while missing := [name for name, client in clients.items() if not client.server_is_ready()]:
            if time.monotonic() >= deadline:
                raise TimeoutError(f'Navigation actions undiscovered: {missing}')
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        for client in clients.values():
            client.destroy()
    print(f'Discovered all {len(NAVIGATION_ACTIONS)} Nav2 action servers', flush=True)
    assert_costmaps(node, '', STOCK_FOOTPRINT, (0.01, 0.01), (0.55, 0.60))
    assert_controller_costmap_policy(node)
    verify_outline_and_recovery(node)
    verify_transit_progress(node)

    node.action(NavigateToPose, 'navigate_to_pose', NavigateToPose.Goal(pose=node.pose(3.0, 2.0)))
    indices = []
    path = Path(header=node.pose(node.x, node.y).header,
                poses=[node.pose(3.0 + index * 0.1, 2.0) for index in range(9)])
    goal = FollowPath.Goal(path=path, controller_id='FollowPath', goal_checker_id='cut_goal_checker',
                           progress_checker_id='progress_checker', path_handler_id='PathHandler')
    node.action(FollowPath, 'follow_path', goal,
                feedback_callback=lambda msg: indices.append(msg.feedback.tracking_feedback.current_path_index))
    assert indices and max(indices) > 0 and node.x > 3.65
    dock = DockRobot.Goal(use_dock_id=False, dock_pose=node.pose(4.6, 2.0), dock_type='mower_charging_dock',
                          max_staging_time=20.0, navigate_to_staging_pose=True)
    docked = node.action(DockRobot, 'dock_robot', dock)
    assert docked.success and node.x >= 4.52
    print(f'Nav2 transit, FollowPath indices and charging completed at ({node.x:.2f}, {node.y:.2f})', flush=True)
    shutdown = node.call(ManageLifecycleNodes, 'lifecycle_manager_navigation/manage_nodes',
                         ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.SHUTDOWN))
    assert shutdown.success, shutdown
    for name in NAVIGATION_NODES:
        state = node.call(GetState, f'{name}/get_state', GetState.Request()).current_state
        assert state.id == State.PRIMARY_STATE_FINALIZED, (name, state)
    print('Nav2 lifecycle shutdown finalized all five servers', flush=True)
    verify_namespaced_costmaps(node)


if __name__ == '__main__':
    #: Select a coverage provider and the scope of the navigation check.
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--provider', choices=['slic3r', 'example', 'fields2cover'], default='slic3r')
    parser.add_argument('--coverage-only', action='store_true')
    #: Run settings supplied by the smoke test launcher.
    args = parser.parse_args()
    rclpy.init()
    #: Simulated motion and sensor source shared by the test actions.
    node = Plant()
    try:
        if args.coverage_only:
            smoke(node, args.provider, True)
        else:
            with navigation_launch(FilePath('nav.log')):
                smoke(node, args.provider)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
