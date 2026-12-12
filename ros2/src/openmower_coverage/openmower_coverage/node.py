"""Cancellable ROS 2 coverage broker and independently runnable providers."""

import copy
import functools
import math
import time
from dataclasses import asdict
from pathlib import Path
from threading import Lock

import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Point32, Polygon, PoseStamped
from openmower_interfaces.action import PlanCoverage
from openmower_interfaces.msg import CoverageSegment
from openmower_interfaces.srv import GetMap
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from shapely.errors import GEOSException

from openmower_map.storage import parse_json, revision_of, validate_document

from .fields2cover import VERSION as FIELDS2COVER_VERSION, plan_fields2cover
from .geometry import (MAX_SAMPLES, MAX_SEGMENTS, TRACKING_MARGIN, Settings, authorize_area,
                       stable_id, validate_path)
from .planners import (EXAMPLE_VERSION, SLIC3R_VERSION, PlanCanceled, check_running,
                       plan_example, plan_slic3r, sample_line, split_at_sharp_turns)


def settings_of(request):
    settings = Settings(request.fill_type, request.angle, request.distance, request.outer_offset,
                        request.outline_count, request.outline_overlap_count, request.skip_area_outline,
                        request.skip_obstacle_outlines, request.skip_fill, request.allow_reverse,
                        request.allow_pivot, request.min_turn_radius, request.cut_width,
                        request.clearance_radius, request.tracking_margin or TRACKING_MARGIN)
    settings.validate()
    return settings


def coordinates(polygon):
    if any(not math.isfinite(point.z) or abs(point.z) > 1e-4 for point in polygon.points):
        raise ValueError('coverage polygons must lie in the map plane')
    return [(point.x, point.y) for point in polygon.points]


def polygon_message(points):
    return Polygon(points=[Point32(x=float(x), y=float(y), z=0.0) for x, y in points])


def yaw_from_pose(pose):
    q = pose.orientation
    p = pose.position
    if (not all(math.isfinite(value) for value in (p.x, p.y, p.z, q.w, q.x, q.y, q.z)) or
            abs(p.z) > 1e-4 or abs(q.x) > 1e-4 or abs(q.y) > 1e-4 or
            abs(math.hypot(q.w, q.z) - 1.0) > 1e-3):
        raise ValueError('provider pose must have a finite planar position and unit yaw quaternion')
    yaw = math.atan2(2.0 * q.w * q.z, 1.0 - 2.0 * q.z * q.z)
    return p.x, p.y, yaw


def build_segment(points, request):
    segment = CoverageSegment(kind=CoverageSegment.CUT, direction=CoverageSegment.FORWARD)
    segment.path.header = request.header
    for index, (x, y) in enumerate(points):
        a, b = points[index:index + 2] if index + 1 < len(points) else points[-2:]
        yaw = math.atan2(b[1] - a[1], b[0] - a[0])
        pose = PoseStamped(header=request.header)
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        segment.path.poses.append(pose)
    return segment


class CoverageServer(Node):
    def __init__(self, provider=None):
        role = 'openmower_coverage' if provider is None else f'openmower_coverage_{provider}'
        super().__init__(role)
        self.group = ReentrantCallbackGroup()
        self.busy = Lock()
        self.timeout = self.declare_parameter('planning_timeout_s', 30.0).value
        if not math.isfinite(self.timeout) or self.timeout <= 0.0:
            raise ValueError('planning_timeout_s must be positive')
        endpoint = 'coverage/plan' if provider is None else f'coverage/providers/{provider}'
        endpoint = self.declare_parameter('action_name', endpoint).value
        if provider is None:
            self.frame = self.declare_parameter('frame_id', 'map').value
            self.min_clearance = self.declare_parameter('minimum_clearance_radius', 0.38).value
            self.min_tracking_margin = self.declare_parameter('minimum_tracking_margin', TRACKING_MARGIN).value
            if not math.isfinite(self.min_tracking_margin) or not 0.0 < self.min_tracking_margin <= 10.0:
                raise ValueError('minimum_tracking_margin must be positive and at most ten metres')
            if not math.isfinite(self.min_clearance) or self.min_clearance < 0.0:
                raise ValueError('minimum_clearance_radius must be finite and nonnegative')
            target = self.declare_parameter('provider_action', 'coverage/providers/slic3r').value
            if self.resolve_topic_name(target) == self.resolve_topic_name(endpoint):
                raise ValueError('provider action must have a distinct name from the coverage broker')
            self.map = self.create_client(GetMap, 'map/get', callback_group=self.group)
            self.remote = ActionClient(self, PlanCoverage, target, callback_group=self.group)
            self.plan = self.plan_remote
        elif provider == 'legacy':
            from openmower_interfaces.srv import LegacyPlanPath

            service = self.declare_parameter('legacy_service', 'coverage/legacy/plan_path').value
            self.provider = self.declare_parameter('legacy_provider_name', 'legacy').value
            self.provider_version = self.declare_parameter('legacy_provider_version', '1').value
            self.legacy_type = LegacyPlanPath
            self.legacy_client = self.create_client(LegacyPlanPath, service, callback_group=self.group)
            self.plan = self.plan_legacy
        else:
            workers = {
                'slic3r': (plan_slic3r, SLIC3R_VERSION, 'slic3r_paths'),
                'fields2cover': (plan_fields2cover, FIELDS2COVER_VERSION, 'fields2cover_swaths'),
            }
            if provider in workers:
                planner, self.provider_version, executable = workers[provider]
                install = Path(get_package_prefix('openmower_coverage'))
                default_worker = install / 'lib' / 'openmower_coverage' / executable
                worker = self.declare_parameter('worker', str(default_worker)).value
                self.generator = functools.partial(planner, worker)
            else:
                self.provider_version = EXAMPLE_VERSION
                self.generator = plan_example
            self.provider = provider
            self.plan = self.plan_local
        self.server = ActionServer(self, PlanCoverage, endpoint, self.execute,
                                   goal_callback=self.accept, cancel_callback=self.cancel,
                                   callback_group=self.group)

    def accept(self, _request):
        return GoalResponse.ACCEPT if self.busy.acquire(blocking=False) else GoalResponse.REJECT

    @staticmethod
    def cancel(_request):
        return CancelResponse.ACCEPT

    def execute(self, handle):
        deadline = time.monotonic() + self.timeout
        canceled = lambda: handle.is_cancel_requested
        try:
            check_running(canceled, deadline)
            result = self.plan(handle.request, canceled, deadline)
            check_running(canceled, deadline)
            handle.publish_feedback(PlanCoverage.Feedback(progress=1.0))
            handle.succeed()
            return result
        except PlanCanceled as error:
            handle.canceled()
            return PlanCoverage.Result(reason=str(error))
        except (ValueError, TypeError, OSError, RuntimeError, GEOSException) as error:
            if canceled():
                handle.canceled()
            else:
                handle.abort()
            return PlanCoverage.Result(reason=str(error))
        finally:
            self.busy.release()

    @staticmethod
    def wait_future(future, canceled, deadline):
        while not future.done():
            check_running(canceled, deadline)
            time.sleep(0.02)
        check_running(canceled, deadline)
        return future.result()

    def get_map(self, revision, canceled, deadline):
        while not self.map.wait_for_service(timeout_sec=0.05):
            check_running(canceled, deadline)
        future = self.map.call_async(GetMap.Request())
        try:
            response = self.wait_future(future, canceled, deadline)
        except (PlanCanceled, TimeoutError):
            self.map.remove_pending_request(future)
            raise
        if not response.success or response.revision != revision:
            raise ValueError(response.reason if not response.success else 'map revision changed while planning')
        document = parse_json(response.map_json)
        validate_document(document)
        if revision_of(document) != revision:
            raise ValueError('map service returned inconsistent data and revision')
        return document

    def plan_local(self, request, canceled, deadline):
        if not request.header.frame_id or not request.map_revision or not request.area_id:
            raise ValueError('coverage requires a frame, map revision and area ID')
        settings = settings_of(request)
        outline = coordinates(request.outline)
        holes = [coordinates(polygon) for polygon in request.holes]
        lines = self.generator(outline, holes, settings, canceled, deadline)
        segments = []
        count = 0
        for line, is_outline in lines:
            legs = split_at_sharp_turns(line) if self.provider == 'slic3r' and is_outline else [line]
            for leg in legs:
                check_running(canceled, deadline)
                points = sample_line(leg, sample_limit=MAX_SAMPLES - count)
                if len(points) <= 1:
                    continue
                count += len(points)
                if len(segments) >= MAX_SEGMENTS:
                    raise ValueError('coverage exceeds the segment limit after splitting sharp corners')
                segment = build_segment(points, request)
                segment.outline_classification = segment.OUTLINE if is_outline else segment.INFILL
                segment.id = stable_id((request.map_revision, request.area_id, len(segments), points))
                segment.sample_ids = [f'{segment.id}:{index}' for index in range(len(points))]
                segments.append(segment)
        if not segments:
            raise ValueError('provider found no coverage paths for the requested area and clearance')
        plan_id = 'provider:' + stable_id([segment.id for segment in segments])
        return PlanCoverage.Result(success=True, plan_id=plan_id, segments=segments,
                                   provider=self.provider, provider_version=self.provider_version)

    def plan_legacy(self, request, canceled, deadline):
        if not request.header.frame_id or not request.map_revision or not request.area_id:
            raise ValueError('coverage requires a frame, map revision and area ID')
        settings_of(request)
        goal = self.legacy_type.Request()
        for field in goal.get_fields_and_field_types():
            setattr(goal, field, getattr(request, field))
        while not self.legacy_client.wait_for_service(timeout_sec=0.05):
            check_running(canceled, deadline)
        future = self.legacy_client.call_async(goal)
        try:
            response = self.wait_future(future, canceled, deadline)
        except (PlanCanceled, TimeoutError):
            # ROS services have no cancellation protocol. Remove our pending request
            # so an expired response cannot authorize cutting or complete a later goal.
            self.legacy_client.remove_pending_request(future)
            raise
        if not response.success or not 1 <= len(response.paths) <= MAX_SEGMENTS:
            raise ValueError(response.reason or 'legacy service returned no usable paths')
        if sum(len(item.path.poses) for item in response.paths) > MAX_SAMPLES:
            raise ValueError('legacy service returned too many path samples')
        segments = []
        for item in response.paths:
            check_running(canceled, deadline)
            if item.classification == item.CUT:
                kind = CoverageSegment.CUT
            elif item.classification == item.TRANSFER:
                kind = CoverageSegment.TRANSFER
            else:
                raise ValueError('legacy service must declare cut or transfer for every path')
            if item.direction not in (CoverageSegment.FORWARD, CoverageSegment.REVERSE):
                raise ValueError('legacy service must declare a driving direction for every path')
            segment = CoverageSegment(kind=kind, direction=item.direction, path=item.path)
            if kind == CoverageSegment.CUT:
                segment.outline_classification = segment.OUTLINE if item.is_outline else segment.INFILL
            samples = [yaw_from_pose(pose.pose) for pose in segment.path.poses]
            segment.id = stable_id((request.map_revision, request.area_id, len(segments),
                                    segment.kind, segment.direction, samples))
            segment.sample_ids = [f'{segment.id}:{index}' for index in range(len(samples))]
            segments.append(segment)
        plan_id = 'provider:' + stable_id([segment.id for segment in segments])
        return PlanCoverage.Result(success=True, plan_id=plan_id, segments=segments,
                                   provider=self.provider, provider_version=self.provider_version)

    @staticmethod
    def cancel_late_goal(future):
        if future.cancelled() or future.exception() is not None:
            return
        goal = future.result()
        if goal.accepted:
            goal.cancel_goal_async()

    def plan_remote(self, request, canceled, deadline):
        if request.header.frame_id != self.frame or not request.map_revision or not request.area_id:
            raise ValueError('coverage requires the map frame, map revision and area ID')
        if not math.isfinite(request.tracking_margin) or request.tracking_margin < 0:
            raise ValueError('tracking_margin must be finite and nonnegative')
        request.tracking_margin = max(request.tracking_margin, self.min_tracking_margin)
        settings = settings_of(request)
        if settings.clearance_radius < self.min_clearance:
            raise ValueError('requested clearance radius is below the configured footprint radius')
        document = self.get_map(request.map_revision, canceled, deadline)
        cut_area, drivable, obstacles = authorize_area(document, request.area_id,
                                                        coordinates(request.outline),
                                                        [coordinates(hole) for hole in request.holes])
        goal = copy.deepcopy(request)
        goal.holes = [polygon_message(ring) for ring in obstacles]
        while not self.remote.wait_for_server(timeout_sec=0.05):
            check_running(canceled, deadline)
        future = self.remote.send_goal_async(goal)
        try:
            remote_goal = self.wait_future(future, canceled, deadline)
        except (PlanCanceled, TimeoutError):
            future.add_done_callback(self.cancel_late_goal)
            raise
        if not remote_goal.accepted:
            raise ValueError('coverage provider rejected the request')
        try:
            response = self.wait_future(remote_goal.get_result_async(), canceled, deadline)
        except (PlanCanceled, TimeoutError):
            remote_goal.cancel_goal_async()
            raise
        result = response.result
        if response.status != GoalStatus.STATUS_SUCCEEDED or not result.success:
            raise ValueError(result.reason or 'coverage provider did not complete successfully')
        self.validate_result(result, request, settings, cut_area, drivable, canceled, deadline)
        self.get_map(request.map_revision, canceled, deadline)
        return result

    def validate_result(self, result, request, settings, cut_area, drivable, canceled, deadline):
        if not result.provider or not result.provider_version or not 1 <= len(result.segments) <= MAX_SEGMENTS:
            raise ValueError('provider returned an invalid identity or segment count')
        sample_count = sum(len(segment.path.poses) for segment in result.segments)
        if sample_count > MAX_SAMPLES:
            raise ValueError('provider returned too many path samples')
        records = []
        has_cut = False
        for segment in result.segments:
            check_running(canceled, deadline)
            if segment.outline_classification not in (
                    segment.OUTLINE_UNKNOWN, segment.OUTLINE, segment.INFILL):
                raise ValueError('provider returned an invalid outline classification')
            if segment.path.header.frame_id != self.frame or any(
                    pose.header.frame_id != self.frame for pose in segment.path.poses):
                raise ValueError('provider path uses the wrong frame')
            samples = [yaw_from_pose(pose.pose) for pose in segment.path.poses]
            if segment.kind == CoverageSegment.CUT:
                has_cut = True
                region, clearance = cut_area, settings.clearance
            elif segment.kind == CoverageSegment.TRANSFER:
                region, clearance = drivable, settings.clearance_radius + settings.tracking_margin
            else:
                raise ValueError('provider did not classify the segment')
            validate_path(samples, region, clearance, segment.direction, settings)
            records.append((segment.kind, segment.direction, samples))
        if not has_cut:
            raise ValueError('provider returned no cutting segments')
        digest = stable_id((request.map_revision, request.area_id, self.frame, asdict(settings),
                            result.provider, result.provider_version, records))
        result.plan_id = ('preview:' if request.preview_only else 'plan:') + digest
        for index, segment in enumerate(result.segments):
            segment.id = f'{digest}:{index}'
            segment.sample_ids = [f'{segment.id}:{sample}' for sample in range(len(segment.path.poses))]


def _main(provider=None):
    rclpy.init()
    node = CoverageServer(provider)
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


def broker_main():
    _main()


def example_main():
    _main('example')


def slic3r_main():
    _main('slic3r')


def legacy_main():
    _main('legacy')


def fields2cover_main():
    _main('fields2cover')
