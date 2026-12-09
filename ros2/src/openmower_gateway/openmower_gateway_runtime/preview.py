"""Translate a legacy area preview into a read-only coverage goal."""

import math
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point32, Polygon
from openmower_interfaces.action import PlanCoverage
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.parameter import parameter_value_to_python

from .wire import RpcError

SETTINGS = {
    'mowing_distance': 'distance', 'outline_offset': 'outer_offset', 'outline_count': 'outline_count',
    'outline_overlap_count': 'outline_overlap_count', 'skip_area_outline': 'skip_area_outline',
    'skip_obstacle_outlines': 'skip_obstacle_outlines', 'skip_fill': 'skip_fill',
    'allow_reverse': 'allow_reverse', 'allow_pivot': 'allow_pivot', 'min_turn_radius': 'min_turn_radius',
    'cut_width': 'cut_width', 'clearance_radius': 'clearance_radius',
}
PREVIEW_TIMEOUT = 8.0


def polygon(points):
    if not isinstance(points, list) or not 3 <= len(points) <= 5000:
        raise RpcError(-32602, 'Each preview polygon needs between 3 and 5000 coordinates')
    values = []
    for point in points:
        x, y = point['x'], point['y']
        if not all(type(value) in (float, int) and math.isfinite(value) and abs(value) <= 1e7
                   for value in (x, y)):
            raise RpcError(-32602, 'Preview polygon coordinates must be finite map points')
        values.append(Point32(x=float(x), y=float(y)))
    return Polygon(points=values)


def simplify(points, tolerance=0.01):
    """Keep original sample indices at vertices within the requested line error."""
    if len(points) < 3:
        return list(range(len(points)))
    keep = {0, len(points) - 1}
    ranges = [(0, len(points) - 1)]
    remaining = 100000
    while ranges and remaining > 0:
        start, end = ranges.pop()
        x, y = points[start]
        dx, dy = points[end][0] - x, points[end][1] - y
        length = math.hypot(dx, dy)
        farthest, index = tolerance, None
        remaining -= end - start
        for offset in range(start + 1, end):
            px, py = points[offset]
            distance = abs(dx * (py - y) - dy * (px - x)) / length if length else math.hypot(px - x, py - y)
            if distance > farthest:
                farthest, index = distance, offset
        if index is not None:
            keep.add(index)
            ranges.extend(((start, index), (index, end)))
    return sorted(keep)


class Preview:
    def __init__(self, gateway):
        self.gateway = gateway
        self.parameters = gateway.create_client(GetParameters, 'openmower_mission/get_parameters')
        self.planner = ActionClient(gateway, PlanCoverage, 'coverage/plan')
        self.active = None

    def expire(self, now):
        if self.active is None or now < self.active['deadline']:
            return
        work = self.active
        self.active = None
        if work['goal'] is not None:
            work['goal'].cancel_goal_async()
        work['reply'](error=RpcError(-32001, 'Coverage preview timed out'))

    def request(self, params, packet, request_id):
        gateway = self.gateway
        if not isinstance(params, dict) or not isinstance(params.get('area_id'), str):
            raise RpcError(-32602, 'Coverage previews require the ID of an existing mowing area')
        if not gateway.map_document or not self.planner.server_is_ready() or self.active is not None:
            raise RpcError(-32001, 'Coverage provider is unavailable or busy')
        area_id = params['area_id']
        area = next((area for area in gateway.map_document['areas'] if area['id'] == area_id), None)
        if area is None:
            raise RpcError(-32602, 'Mowing area was not found')
        properties = area.get('properties', {})
        outline = polygon(params.get('outline', area['outline']))
        obstacles = params.get('obstacles', area.get('holes', []))
        if not isinstance(obstacles, list) or len(obstacles) > 64:
            raise RpcError(-32602, 'Expected a bounded list of obstacle polygons')
        goal = PlanCoverage.Goal(map_revision=gateway.map_revision, area_id=area_id,
                                 outline=outline, holes=[polygon(hole) for hole in obstacles],
                                 preview_only=True)
        goal.header.frame_id = 'map'
        goal.header.stamp = gateway.get_clock().now().to_msg()

        overrides = {}
        for name in ('angle', 'outline_offset', 'outline_count', 'outline_overlap_count'):
            value = params.get(name, properties.get(name))
            if value is None:
                continue
            if (type(value) not in (int, float) or not math.isfinite(value) or
                    (name.endswith('count') and (type(value) is not int or not 0 <= value <= 255))):
                raise RpcError(-32602, f'Invalid preview parameter {name}')
            overrides[name] = value

        work = {'deadline': time.monotonic() + PREVIEW_TIMEOUT, 'goal': None,
                'reply': lambda result=None, error=None: gateway.rpc.reply(packet, request_id, result, error)}
        self.active = work
        names = [*SETTINGS, 'fill', 'mow_angle_degrees']

        def configured(response, error):
            if self.active is not work:
                return
            if error is not None:
                self.finish(work, error=error)
                return
            try:
                runtime = dict(zip(names, map(parameter_value_to_python, response.values), strict=True))
                for name, field in SETTINGS.items():
                    setattr(goal, field, overrides.get(name, runtime[name]))
                goal.fill_type = goal.FILL_CONCENTRIC if runtime['fill'] == 'concentric' else goal.FILL_LINEAR
                base = goal.outline.points[0]
                default_angle = next((math.atan2(point.y - base.y, point.x - base.x)
                                      for point in goal.outline.points[1:]
                                      if math.hypot(point.x - base.x, point.y - base.y) > 2.0), 0.0)
                goal.angle = math.remainder(overrides.get('angle', default_angle) +
                                            math.radians(runtime['mow_angle_degrees']), math.tau)
                future = self.planner.send_goal_async(goal)
                future.add_done_callback(lambda reply: self.accepted(work, goal, reply))
            except (TypeError, ValueError, AssertionError, RuntimeError):
                self.finish(work, error=RpcError(-32001, 'Coverage settings are unavailable'))

        gateway.rpc.call(self.parameters, GetParameters.Request(names=names), configured)

    def accepted(self, work, goal, future):
        try:
            handle = future.result()
        except Exception:
            self.finish(work, error=RpcError(-32001, 'Could not start coverage preview'))
            return
        if self.active is not work:
            if handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted:
            self.finish(work, error=RpcError(-32001, 'Coverage provider is busy'))
            return
        work['goal'] = handle
        handle.get_result_async().add_done_callback(lambda reply: self.result(work, goal, reply))

    def result(self, work, goal, future):
        if self.active is not work:
            return
        try:
            reply = future.result()
            if reply.status != GoalStatus.STATUS_SUCCEEDED or not reply.result.success:
                raise RpcError(-32002, reply.result.reason or 'Coverage preview failed')
            paths = []
            for segment in reply.result.segments:
                points = [(p.pose.position.x, p.pose.position.y) for p in segment.path.poses]
                indices = simplify(points)
                paths.append({'is_outline': False, 'pose_index': indices,
                              'points': [[round(coord, 3) for coord in points[index]] for index in indices]})
            self.finish(work, result={'area_id': goal.area_id, 'angle': goal.angle, 'paths': paths,
                                      'plan_id': reply.result.plan_id})
        except RpcError as error:
            self.finish(work, error=error)
        except (ValueError, RuntimeError):
            self.finish(work, error=RpcError(-32603, 'Could not decode coverage preview'))

    def finish(self, work, result=None, error=None):
        if self.active is work:
            self.active = None
            work['reply'](result, error)
