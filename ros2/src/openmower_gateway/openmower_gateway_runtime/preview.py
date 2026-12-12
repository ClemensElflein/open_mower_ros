"""Translate app area previews into read-only coverage goals."""

import hashlib
import math
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point32, Polygon
from openmower_interfaces.action import PlanCoverage
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.parameter import parameter_value_to_python

from .wire import RpcError, encode

#: Mission parameter names mapped to their coverage action goal fields.
SETTINGS = {
    'mowing_distance': 'distance', 'outline_offset': 'outer_offset', 'outline_count': 'outline_count',
    'outline_overlap_count': 'outline_overlap_count', 'skip_area_outline': 'skip_area_outline',
    'skip_obstacle_outlines': 'skip_obstacle_outlines', 'skip_fill': 'skip_fill',
    'allow_reverse': 'allow_reverse', 'allow_pivot': 'allow_pivot', 'min_turn_radius': 'min_turn_radius',
    'cut_width': 'cut_width', 'clearance_radius': 'clearance_radius',
}
#: Monotonic time budget in seconds for parameter lookup and coverage planning.
PREVIEW_TIMEOUT = 8.0


def polygon(points):
    """Convert a bounded list of finite map coordinates to a ROS polygon."""
    if not isinstance(points, list) or not 3 <= len(points) <= 5000:
        raise RpcError(-32602, 'Each preview polygon needs between 3 and 5000 coordinates')
    values = []
    for point in points:
        x, y = point['x'], point['y']
        if not all(type(value) in (float, int) and math.isfinite(value) and abs(value) <= 10_000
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
    for start, end in ranges:
        keep.update(range(start, end + 1))
    return sorted(keep)


class Preview:
    """Coordinate one read-only coverage goal with the requesting app."""

    def __init__(self, gateway, provider_action):
        """Connect to mission settings, the map-aware broker and an optional draft provider."""
        self.gateway = gateway
        self.parameters = gateway.create_client(GetParameters, 'openmower_mission/get_parameters')
        self.planner = ActionClient(gateway, PlanCoverage, 'coverage/plan')
        self.provider = ActionClient(gateway, PlanCoverage, provider_action) if provider_action else None
        self.active = None

    def expire(self, now):
        """Cancel an overdue accepted goal and return the timeout to its caller."""
        if self.active is None or now < self.active['deadline']:
            return
        work = self.active
        self.active = None
        if work['goal'] is not None:
            work['goal'].cancel_goal_async()
        work['reply'](error=RpcError(-32001, 'Coverage preview timed out'))

    def request(self, params, packet, request_id):
        """Route saved areas through the broker and unsaved geometry to the provider."""
        gateway = self.gateway
        if not isinstance(params, dict):
            raise RpcError(-32602, 'Expected preview parameters as an object')
        area_id = params.get('area_id', '')
        if not isinstance(area_id, str) or len(area_id) > 128:
            raise RpcError(-32602, 'Preview area_id must be a string')
        mission = gateway.fresh(gateway.mission, time.monotonic())
        if mission is None or mission.state not in ('Ready', 'Docked', 'Paused', 'Recording'):
            raise RpcError(-32001, 'Pause the mission before requesting a coverage preview')
        if self.active is not None:
            raise RpcError(-32001, 'A coverage preview is already running')
        areas = gateway.map_document['areas'] if gateway.map_document else []
        area = next((entry for entry in areas if entry['id'] == area_id), None)
        if area is None and (area_id or 'outline' not in params):
            raise RpcError(-32602, 'Choose a saved area or supply an unsaved outline')
        properties = area.get('properties', {}) if area else {}
        outline = polygon(params.get('outline', area['outline'] if area else None))
        raw_preview = 'outline' in params or 'obstacles' in params
        planner = self.provider if raw_preview else self.planner
        if planner is None or not planner.server_is_ready():
            if raw_preview:
                raise RpcError(-32001, 'The configured coverage provider is unavailable for unsaved previews')
            raise RpcError(-32001, 'The coverage planner is unavailable')
        obstacles = params.get('obstacles', area.get('holes', []) if area else [])
        if (raw_preview and area is not None and 'obstacles' not in params):
            obstacles = [*obstacles, *(entry['outline'] for entry in areas
                          if entry.get('properties', {}).get('type') == 'obstacle'
                          and entry.get('properties', {}).get('active', True))]
        if not isinstance(obstacles, list) or len(obstacles) > 64:
            raise RpcError(-32602, 'Expected a bounded list of obstacle polygons')
        holes = [polygon(hole) for hole in obstacles]
        revision = gateway.map_revision
        if raw_preview:
            geometry = encode([[(point.x, point.y) for point in ring.points] for ring in [outline, *holes]])
            revision = 'preview:' + hashlib.sha256(geometry.encode()).hexdigest()
        goal = PlanCoverage.Goal(map_revision=revision, area_id=area_id or 'unsaved-preview',
                                 outline=outline, holes=holes, preview_only=True)
        goal.header.frame_id = 'map'
        goal.header.stamp = gateway.get_clock().now().to_msg()

        overrides = {}
        for name in ('angle', 'outline_offset', 'outline_count', 'outline_overlap_count'):
            value = params.get(name, properties.get(name))
            if value is None:
                continue
            if (type(value) not in (int, float) or not math.isfinite(value) or
                    (name.endswith('count') and (type(value) is not int or not 0 <= value <= 32))):
                raise RpcError(-32602, f'Invalid preview parameter {name}')
            overrides[name] = value

        progression = getattr(mission, 'angle_offset_radians', None)
        work = {'deadline': time.monotonic() + PREVIEW_TIMEOUT, 'goal': None, 'area_id': area_id,
                'progression': progression, 'unsaved': raw_preview,
                'reply': lambda result=None, error=None: gateway.rpc.reply(packet, request_id, result, error)}
        self.active = work
        names = [*SETTINGS, 'fill', 'mow_angle_degrees', 'mow_angle_offset_is_absolute',
                 'tracking_corridor', 'endpoint_tolerance']

        def configured(response, error):
            """Combine live parameters, area overrides and angle progression before dispatch."""
            if self.active is not work:
                return
            if error is not None:
                self.finish(work, error=error)
                return
            try:
                runtime = dict(zip(names, map(parameter_value_to_python, response.values), strict=True))
                for name, field in SETTINGS.items():
                    setattr(goal, field, overrides.get(name, runtime[name]))
                goal.tracking_margin = max(runtime['tracking_corridor'], runtime['endpoint_tolerance'])
                goal.fill_type = goal.FILL_CONCENTRIC if runtime['fill'] == 'concentric' else goal.FILL_LINEAR
                base = goal.outline.points[0]
                default_angle = next((math.atan2(point.y - base.y, point.x - base.x)
                                      for point in goal.outline.points[1:]
                                      if math.hypot(point.x - base.x, point.y - base.y) > 2.0), 0.0)
                area_angle = 0.0 if runtime['mow_angle_offset_is_absolute'] else overrides.get('angle', default_angle)
                goal.angle = math.remainder(area_angle +
                                            math.radians(runtime['mow_angle_degrees']) +
                                            (progression or 0.0), math.tau)
                future = planner.send_goal_async(goal)
                future.add_done_callback(lambda reply: self.accepted(work, goal, reply))
            except (TypeError, ValueError, AssertionError, RuntimeError):
                self.finish(work, error=RpcError(-32001, 'Coverage settings are unavailable'))

        gateway.rpc.call(self.parameters, GetParameters.Request(names=names), configured)

    def accepted(self, work, goal, future):
        """Watch an accepted goal or cancel it if the preview already expired."""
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
        """Return simplified paths with source pose indices and a preview-only plan ID."""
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
                classification = segment.outline_classification
                paths.append({'is_outline': classification == segment.OUTLINE,
                              'outline_known': classification != segment.OUTLINE_UNKNOWN, 'pose_index': indices,
                              'points': [[round(coord, 3) for coord in points[index]] for index in indices]})
            raw_id = reply.result.plan_id
            identifier = raw_id if raw_id.startswith('preview:') else 'preview:' + raw_id
            self.finish(work, result={'area_id': work['area_id'], 'angle': goal.angle, 'paths': paths,
                                      'plan_id': identifier, 'preview_only': True, 'unsaved': work['unsaved'],
                                      'angle_progression_known': work['progression'] is not None})
        except RpcError as error:
            self.finish(work, error=error)
        except (ValueError, RuntimeError):
            self.finish(work, error=RpcError(-32603, 'Could not decode coverage preview'))

    def finish(self, work, result=None, error=None):
        """Release and answer only the current preview so late callbacks are harmless."""
        if self.active is work:
            self.active = None
            work['reply'](result, error)
