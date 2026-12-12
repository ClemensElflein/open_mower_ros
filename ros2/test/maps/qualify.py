"""Read saved field maps and exercise their stock Slic3r plans through ROS 2."""

import argparse
from contextlib import contextmanager
import hashlib
import json
import math
from pathlib import Path
import re
import tempfile
from textwrap import fill
from threading import Thread
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.collections import LineCollection
from matplotlib.colors import ListedColormap
from matplotlib.figure import Figure
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from nav_msgs.msg import OccupancyGrid
import numpy as np
from openmower_interfaces.action import PlanCoverage
from openmower_interfaces.srv import GetMap
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
import shapely
from shapely.geometry import LineString, Polygon
from shapely.ops import unary_union
from std_msgs.msg import String

from openmower_bringup.configuration import read_yaml
from openmower_bringup.runtime import runtime
from openmower_coverage.node import CoverageServer, polygon_message
from openmower_map.geometry import active_shapes
from openmower_map.node import MapServer
from openmower_map.storage import parse_json, revision_of, ring_points, selected_dock, validate_document, xy


#: Default directory containing one recorded map per yard.
CORPUS = Path(__file__).resolve().parent
#: Grid cell size in meters for the independent raster check.
RESOLUTION = 0.05
#: Maximum seconds to wait for the map server.
MAP_TIMEOUT_S = 60.0
#: Time budget in seconds for a coverage request.
PLAN_TIMEOUT_S = 15.0


def discover_maps(root):
    """Find saved maps one directory below the root in deterministic order."""
    return sorted(path for path in root.glob('*/map.json') if path.is_file())


def active_mowing(field):
    """Select enabled lawn areas in the order used by the mission."""
    result = []
    for area in field['areas']:
        properties = area.get('properties', {})
        if properties.get('type') == 'mow' and properties.get('active', True) and properties.get('mowable', True):
            result.append(area)
    return result


def diagnostic_kind(reason):
    """Remove variable identifiers when matching a diagnostic to its expected type."""
    # GEOS includes coordinates whose printed precision can vary by build.
    return re.sub(r'\[[^\[\]]+\](?=;|$)', '', reason)


def expected_outcomes(path, sha256):
    """Load optional expectations only when pinned to the current map bytes."""
    metadata = path.with_name('expectations.json')
    if not metadata.is_file():
        return {}
    expectations = parse_json(metadata.read_bytes())
    if not isinstance(expectations, dict):
        raise ValueError(f'{metadata} must contain a JSON object')
    if expectations.get('sha256') != sha256:
        raise ValueError(f'{metadata} is pinned to different map bytes')
    floor_key = 'minimum_planned_cut_percent_of_mowable_union'
    if floor_key in expectations:
        floor = expectations[floor_key]
        if type(floor) not in (int, float) or not 0 <= floor <= 100 or not math.isfinite(floor):
            raise ValueError(f'{metadata}: {floor_key} must be a finite number between 0 and 100')
    revision_of(expectations)  # Reject unencodable strings or numbers before copying them into the report.
    return expectations


def stock_settings(data_dir):
    """Resolve the simulation's mower dimensions and planner settings."""
    stock = Path(get_package_share_directory('openmower_bringup')) / 'config' / 'simulation.yaml'
    configuration = runtime(read_yaml(stock), data_dir)
    mission = configuration['mission']
    return {
        'cut_width': mission['cut_width'], 'clearance_radius': mission['clearance_radius'],
        'tracking_margin': configuration['coverage']['minimum_tracking_margin'],
        'distance': mission['mowing_distance'], 'angle': math.radians(mission.get('mow_angle_degrees', 0.0)),
        'absolute_angle': mission.get('mow_angle_offset_is_absolute', False),
        'outer_offset': mission.get('outline_offset', 0.0),
        'outline_count': mission.get('outline_count', 1), 'outline_overlap_count': mission.get('outline_overlap_count', 0),
        'fill_type': PlanCoverage.Goal.FILL_CONCENTRIC if mission.get('fill') == 'concentric' else PlanCoverage.Goal.FILL_LINEAR,
        'allow_pivot': mission.get('allow_pivot', True), 'allow_reverse': mission.get('allow_reverse', False),
        'min_turn_radius': mission.get('min_turn_radius', 0.0), 'skip_fill': mission.get('skip_fill', False),
        'skip_area_outline': mission.get('skip_area_outline', False),
        'skip_obstacle_outlines': mission.get('skip_obstacle_outlines', False),
    }


@contextmanager
def planning_session(path, settings):
    """Run the ROS map and coverage interfaces for one saved yard."""
    rclpy.init(args=['--ros-args', '-p', f'path:={path}', '-p', f'resolution:={RESOLUTION}',
                     '-p', f'planning_timeout_s:={PLAN_TIMEOUT_S}',
                     '-p', f"minimum_clearance_radius:={settings['clearance_radius']}",
                     '-p', f"minimum_tracking_margin:={settings['tracking_margin']}"])
    service_executor = MultiThreadedExecutor(num_threads=4)
    executor = SingleThreadedExecutor()
    servers = []
    observer = planner = None
    worker = None
    try:
        for create in (MapServer, lambda: CoverageServer('slic3r'), CoverageServer):
            server = create()
            servers.append(server)
            service_executor.add_node(server)
        worker = Thread(target=service_executor.spin, daemon=True)
        worker.start()
        observer = Node('saved_map_qualification')
        executor.add_node(observer)
        planner = ActionClient(observer, PlanCoverage, 'coverage/plan')
        yield observer, executor, planner
    finally:
        executor.shutdown()
        if planner is not None:
            planner.destroy()
        if observer is not None:
            observer.destroy_node()
        stopped = service_executor.shutdown(timeout_sec=PLAN_TIMEOUT_S + 1.0, wait_for_threads=False)
        if worker is not None:
            worker.join(timeout=3.0)
        if not stopped or (worker is not None and worker.is_alive()):
            rclpy.try_shutdown()
            raise RuntimeError('Saved-map ROS executor did not stop')
        for server in reversed(servers):
            # Node.destroy_node() does not dispose action waitables. Their
            # goal-expiry timers must be destroyed before the node's clock.
            if isinstance(server, CoverageServer):
                server.server.destroy()
                if hasattr(server, 'remote'):
                    server.remote.destroy()
            server.destroy_node()
        rclpy.try_shutdown()


def wait(executor, future, deadline, what):
    """Spin a ROS executor until the future completes or its deadline expires."""
    remaining = deadline - time.monotonic()
    if remaining > 0.0:
        executor.spin_until_future_complete(future, timeout_sec=remaining)
    if not future.done():
        raise TimeoutError(what)
    return future.result()


def map_geometry(field):
    """Build independent drive and cutting regions and collect geometry warnings."""
    warnings = []
    driving, obstacles = active_shapes(field, warnings)
    drivable = unary_union(driving).difference(unary_union(obstacles))
    cut_exclusions = unary_union([
        Polygon(part.exterior) for exclusion in obstacles for part in shapely.get_parts(exclusion)
        if part.geom_type == 'Polygon'
    ])
    return drivable, cut_exclusions, warnings


def validate_grid(message, drivable):
    """Check grid extent and cell occupancy against the saved drive region."""
    info = message.info
    if (message.header.frame_id != 'map' or info.width <= 0 or info.height <= 0
            or not math.isclose(info.resolution, RESOLUTION, abs_tol=1e-8)):
        raise ValueError('Published map has invalid raster metadata')
    origin = info.origin.position
    q = info.origin.orientation
    if not all(map(math.isfinite, (origin.x, origin.y))) or (origin.z, q.x, q.y, q.z, q.w) != (0, 0, 0, 0, 1):
        raise ValueError('Published map has an invalid raster origin')
    cells = np.asarray(message.data)
    if cells.size != info.width * info.height or not np.isin(cells, [0, 100]).all():
        raise ValueError('Published raster does not have the declared grid of free and occupied cells')
    extent = (origin.x, origin.x + info.width * RESOLUTION, origin.y, origin.y + info.height * RESOLUTION)
    if not drivable.is_empty and not shapely.box(extent[0], extent[2], extent[1], extent[3]).covers(drivable):
        raise ValueError('Published raster extent omits saved drivable geometry')
    shapely.prepare(drivable)
    for start in range(0, cells.size, 16_384):
        batch = cells[start:start + 16_384]
        rows, columns = np.divmod(np.arange(start, start + batch.size), info.width)
        x = origin.x + columns * RESOLUTION
        y = origin.y + rows * RESOLUTION
        rectangles = shapely.box(x, y, x + RESOLUTION, y + RESOLUTION)
        expected_free = shapely.covers(drivable, rectangles)
        if np.any((batch == 0) & ~expected_free):
            raise ValueError('Published raster grants free cells outside the saved drivable geometry')
        if np.any((batch == 100) & expected_free):
            raise ValueError('Published raster marks fully drivable cells as occupied')
    free = int(np.count_nonzero(cells == 0))
    return cells.reshape(info.height, info.width), extent, {
        'width': info.width, 'height': info.height, 'resolution_m': RESOLUTION,
        'free_cells': free, 'free_area_m2': free * RESOLUTION ** 2,
    }


def validate_dock(message, field):
    """Compare the published dock with the selected station in the map."""
    dock = selected_dock(field)
    if dock is None:
        if message.header.frame_id:
            raise ValueError('Published a selected dock for a map without one')
        return None
    pose = message.pose
    location = (pose.position.x, pose.position.y)
    q = pose.orientation
    yaw = 2.0 * math.atan2(q.z, q.w)
    if (message.header.frame_id != 'map' or not all(map(math.isfinite, (*location, q.z, q.w)))
            or q.x != 0.0 or q.y != 0.0 or abs(math.hypot(q.z, q.w) - 1.0) > 1e-8
            or math.dist(location, xy(dock['position'])) > 1e-8
            or abs(math.remainder(yaw - dock['heading'], math.tau)) > 1e-8):
        raise ValueError('Published selected dock differs from the saved coordinates or heading')
    return dock['id']


def outline_shape(area):
    """Convert the saved outer ring to a polygon when enough vertices exist."""
    points = ring_points(area['outline'])
    return Polygon(points) if len(points) >= 3 else Polygon()


def make_goal(area, field, revision, settings):
    """Build the planner request using the mission's coordinate precision and defaults."""
    # Map::coverage calculates its heading from the float32 ROS outline.
    points = np.asarray(ring_points(area['outline']), dtype=np.float32)
    properties = area['properties']
    offsets = points[1:] - points[:1]
    heading = next((math.atan2(dy, dx) for dx, dy in offsets if math.hypot(dx, dy) > 2.0), 0.0)
    request_settings = dict(settings)
    if not request_settings.pop('absolute_angle'):
        request_settings['angle'] += properties.get('angle') if properties.get('angle') is not None else heading
    request_settings['angle'] = math.remainder(request_settings['angle'], math.tau)
    for key in ('outline_count', 'outline_overlap_count'):
        if properties.get(key, -1) != -1:
            request_settings[key] = properties[key]
    if properties.get('outline_offset') is not None:
        request_settings['outer_offset'] = properties['outline_offset']
    goal = PlanCoverage.Goal(
        map_revision=revision, area_id=area['id'], outline=polygon_message(points),
        holes=[polygon_message(ring_points(item['outline'])) for item in field['areas']
               if item.get('properties', {}).get('type') == 'obstacle' and item['properties'].get('active', True)],
        **request_settings,
    )
    goal.header.frame_id = 'map'
    return goal, request_settings


def measure_plan(result, cut_area, drivable, goal):
    """Validate provider output, sweep the cut width and measure path clearance."""
    if (result.provider != 'slic3r' or not result.provider_version or not result.plan_id.startswith('plan:')
            or not result.segments):
        raise ValueError('Accepted result is not a stock Slic3r plan with executable segments')
    paths = []
    swaths = []
    total_samples, distance_m = 0, 0.0
    minimum_cut_clearance = math.inf
    clearance = goal.clearance_radius + goal.tracking_margin
    for segment in result.segments:
        points = [(p.pose.position.x, p.pose.position.y) for p in segment.path.poses]
        if len(points) < 2 or not all(math.isfinite(value) for point in points for value in point):
            raise ValueError('Accepted path contains missing or non-finite samples')
        route = LineString(points)
        if segment.kind not in (segment.CUT, segment.TRANSFER):
            raise ValueError('Accepted path contains an unclassified segment')
        cutting = segment.kind == segment.CUT
        zone = cut_area if cutting else drivable
        minimum = route.distance(zone.boundary)
        required = max(clearance, goal.cut_width / 2.0 + goal.tracking_margin) if cutting else clearance
        if route.length <= 0.0 or not zone.covers(route) or minimum < required - 2e-5:
            raise ValueError('Accepted path lacks the requested geometric clearance')
        if cutting:
            swaths.append(route.buffer(goal.cut_width / 2.0))
            minimum_cut_clearance = min(minimum_cut_clearance, minimum)
        paths.append(points)
        distance_m += route.length
        total_samples += len(points)
    if not swaths:
        raise ValueError('Accepted path contains no cutting segments')
    swath = unary_union(swaths).intersection(cut_area)
    return paths, swath, {'plan_id': result.plan_id, 'provider': result.provider, 'provider_version': result.provider_version,
                          'segments': len(paths), 'cut_segments': len(swaths), 'samples': total_samples,
                          'planned_distance_m': distance_m, 'minimum_cut_clearance_m': minimum_cut_clearance,
                          'planned_cut_swath_m2': swath.area}


def rejection_kind(reason, area, zone, goal):
    """Check a planner rejection against the source geometry and required clearance."""
    outline = outline_shape(area)
    if (reason.startswith(('coverage outline: ', f"area {area['id']}: "))
            and (not outline.is_valid or outline.area == 0.0)):
        return 'invalid_outline'
    clearance = max(goal.clearance_radius, goal.cut_width / 2.0) + goal.tracking_margin
    if reason == 'area is too narrow for the mower clearance' and zone.buffer(-(clearance + 0.001), quad_segs=32).is_empty:
        return 'too_narrow'
    if reason == 'provider found no coverage paths for the requested area and clearance':
        return 'no_paths'
    if reason.startswith('provider path lacks swept clearance'):
        return 'unsafe_result'
    return 'planner_error'


def record_planned_coverage(report, lawn, swaths):
    """Count overlapping swaths once and apply the optional minimum coverage."""
    planned_area = unary_union(swaths).intersection(lawn).area
    percent = 100.0 * planned_area / lawn.area if lawn.area else None
    report['planned_cut_swath_union_m2'] = planned_area
    report['planned_cut_percent_of_mowable_union'] = percent
    minimum = report['minimum_planned_cut_percent_of_mowable_union']
    if minimum is not None and (percent is None or percent < minimum):
        actual = f'{percent:.2f}%' if percent is not None else 'unavailable'
        report['errors'].append(f'Planned cut coverage of the saved mowable union is {actual} '
                                f'with a minimum requirement of {minimum:g}%')


def qualify_map(path, field, report, paths, raster_plot):
    """Check one saved yard through the map server and stock coverage planner."""
    raw = path.read_bytes()
    report['map_sha256'] = hashlib.sha256(raw).hexdigest()
    expectations = expected_outcomes(path, report['map_sha256'])
    report['source'] = expectations.get('source')
    report['minimum_planned_cut_percent_of_mowable_union'] = expectations.get(
        'minimum_planned_cut_percent_of_mowable_union',
    )
    report['planned_cut_percent_of_mowable_union'] = None
    loaded = parse_json(raw)
    revision = revision_of(loaded)
    validate_document(loaded)
    field.update(loaded)
    report['saved_areas'] = len(field['areas'])
    report['saved_docks'] = len(field['docking_stations'])
    mowing = active_mowing(field)
    report['areas'] = [{'id': area['id'], 'name': area['properties'].get('name'), 'outcome': 'not_run'} for area in mowing]
    known_rejections = expectations.get('plan_rejections', {})
    if not mowing or known_rejections.keys() - {area['id'] for area in mowing}:
        raise ValueError('Map must contain active mowing areas and expectations must identify existing mowing areas')
    deadline = time.monotonic() + MAP_TIMEOUT_S
    drivable, cut_exclusions, warnings = map_geometry(field)
    report['raster_warnings'] = []
    for reason in warnings:
        area = next((area for area in field['areas'] if reason.startswith((f"{area['id']}:", f"{area['id']} hole:"))), {})
        report['raster_warnings'].append({'area_id': area.get('id'), 'name': area.get('properties', {}).get('name'),
                                          'reason': reason})
    if sorted(map(diagnostic_kind, warnings)) != sorted(expectations.get('raster_warnings', [])):
        report['errors'].append('Saved-map raster warnings differ from the pinned expectations')

    cut_zones = {}
    swaths = []
    for area in mowing:
        outline = outline_shape(area)
        cut_zones[area['id']] = outline.difference(cut_exclusions) if outline.is_valid else Polygon()
    lawn = unary_union(list(cut_zones.values()))
    report['saved_mowable_union_m2'] = lawn.area

    with tempfile.TemporaryDirectory(prefix='openmower-map-') as temporary:
        copy = Path(temporary) / 'map.json'
        copy.write_bytes(raw)
        settings = stock_settings(copy.parent)
        report['map_revision'] = revision
        report['stock_coverage_settings'] = settings
        blade_radius = settings['cut_width'] / 2.0
        setback = max(settings['clearance_radius'], blade_radius) + settings['tracking_margin']
        # A legal mower centre can sweep one blade radius in every direction.
        # Calculate per area before unioning so overlapping lawns retain their own boundaries.
        report['area_within_blade_reach_m2'] = unary_union([
            zone.buffer(-setback, quad_segs=32).buffer(blade_radius, quad_segs=32).intersection(zone)
            for zone in cut_zones.values()
        ]).area
        with planning_session(copy, settings) as (observer, executor, planner):
            snapshots = {}
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            for name, kind in (('map', OccupancyGrid), ('map/json', String), ('map/selected_dock', PoseStamped)):
                observer.create_subscription(kind, name, lambda message, name=name: snapshots.update({name: message}), latched)
            service = observer.create_client(GetMap, 'map/get')
            if not service.wait_for_service(timeout_sec=5.0) or not planner.wait_for_server(timeout_sec=5.0):
                raise TimeoutError('Saved-map service or Slic3r broker unavailable')
            answer = wait(executor, service.call_async(GetMap.Request()), deadline, 'Saved-map read timed out')
            if not answer.success or answer.revision != revision or parse_json(answer.map_json) != field:
                raise ValueError(f'Served map differs from the saved map: {answer.reason}')
            if answer.reason != '; '.join(warnings):
                report['errors'].append(f'Published map diagnostics disagree with its geometry: {answer.reason}')
            while len(snapshots) < 3 and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=min(0.10, max(0.0, deadline - time.monotonic())))
            if len(snapshots) < 3 or parse_json(snapshots['map/json'].data) != field:
                raise ValueError('Missing or inconsistent published map snapshots')
            try:
                report['selected_dock'] = validate_dock(snapshots['map/selected_dock'], field)
                cells, extent, report['raster'] = validate_grid(snapshots['map'], drivable)
                raster_plot.update(cells=cells, extent=extent)
            except ValueError as error:
                report['errors'].append(str(error))

            for area, row in zip(mowing, report['areas'], strict=True):
                if time.monotonic() >= deadline:
                    report['errors'].append('Saved-map qualification exceeded its planning budget')
                    break
                expected = known_rejections.get(area['id'])
                try:
                    goal, row['coverage_settings'] = make_goal(area, field, revision, settings)
                    area_deadline = min(deadline, time.monotonic() + PLAN_TIMEOUT_S + 2.0)
                    handle = wait(executor, planner.send_goal_async(goal), area_deadline, 'Coverage goal timed out')
                    if not handle.accepted:
                        raise RuntimeError('Slic3r coverage broker rejected the action goal')
                    try:
                        answer = wait(executor, handle.get_result_async(), area_deadline, 'Coverage plan timed out')
                    except TimeoutError:
                        handle.cancel_goal_async()
                        raise
                    result = answer.result
                    cut_area = cut_zones[area['id']]
                    row['saved_mowable_area_m2'] = cut_area.area
                    if answer.status == GoalStatus.STATUS_SUCCEEDED and result.success:
                        routes, swath, metrics = measure_plan(result, cut_area, drivable, goal)
                        paths.extend(routes)
                        swaths.append(swath)
                        row.update(outcome='planned', **metrics)
                        if expected:
                            report['errors'].append(f"{area['id']} unexpectedly planned successfully")
                    else:
                        reason = result.reason or f'action status {answer.status}'
                        kind = rejection_kind(reason, area, cut_area, goal)
                        matched = (answer.status == GoalStatus.STATUS_ABORTED and not result.success
                                   and kind in ('invalid_outline', 'too_narrow', 'no_paths')
                                   and expected == {'kind': kind, 'reason': diagnostic_kind(reason)})
                        row.update(outcome='expected_rejection' if matched else 'rejected', kind=kind, reason=reason)
                        if not matched:
                            report['errors'].append(f"{area['id']} {kind}: {reason}")
                except (AssertionError, TypeError, ValueError, RuntimeError, TimeoutError, shapely.errors.GEOSException) as error:
                    row.update(outcome='error', reason=str(error))
                    report['errors'].append(f"{area['id']}: {error}")
        if copy.read_bytes() != raw or path.read_bytes() != raw:
            raise RuntimeError('Map bytes changed during the saved-map qualification')
    record_planned_coverage(report, lawn, swaths)


def plot_map(path, field, report, paths, raster):
    """Overlay the returned raster and planned paths on the recorded yard."""
    figure = Figure(figsize=(12, 8), dpi=140, facecolor='#f6f8fa')
    FigureCanvasAgg(figure)
    axes = figure.add_axes((0.08, 0.13, 0.64, 0.73))
    if raster:
        axes.imshow(raster['cells'], extent=raster['extent'], origin='lower', interpolation='nearest',
                    cmap=ListedColormap(['#dcebdc', '#f4f6f7']), vmin=0, vmax=100)
    colors = {'mow': '#416f54', 'nav': '#6e8198', 'obstacle': '#ab6454'}
    omitted = {warning['area_id'] for warning in report.get('raster_warnings', [])
               if '; area omitted from free space' in warning['reason']}
    for area in field.get('areas', []):
        kind = area.get('properties', {}).get('type')
        color, style = colors.get(kind, '#a8afb5'), ':' if kind == 'nav' else '-'
        if area['id'] in omitted:
            color, style = '#9b5b95', '--'
        for ring in [area['outline'], *area.get('holes', [])]:
            points = ring_points(ring)
            if len(points) >= 2:
                closed_ring = [*points, points[0]]
                axes.plot(*zip(*closed_ring), color=color, linewidth=0.85, linestyle=style, zorder=2)
    if paths:
        axes.add_collection(LineCollection(paths, colors='#2d51a4', linewidths=0.9, zorder=3))
    dock = selected_dock(field) if field else None
    if dock:
        axes.scatter(*xy(dock['position']), marker='D', s=32, color='#243448', zorder=5)
    axes.set_aspect('equal')
    axes.autoscale_view()
    axes.set_xlabel('Map x (m)')
    axes.set_ylabel('Map y (m)')
    figure.text(0.08, 0.94, report['map'], fontsize=22, weight='bold', color='#243448')
    status = 'Qualification failed' if report['errors'] else 'Qualification passed'
    figure.text(0.08, 0.902, f'Published raster and accepted Slic3r plans  ·  {status}', color='#243448')
    counts = [f"{sum(area['outcome'] == 'planned' for area in report['areas'])} of {len(report['areas'])} areas planned",
              f"{len(report.get('raster_warnings', []))} raster geometry warnings"]
    percent = report.get('planned_cut_percent_of_mowable_union')
    if percent is not None:
        minimum = report['minimum_planned_cut_percent_of_mowable_union']
        floor = f' ({minimum:g}% required)' if minimum is not None else ''
        counts.extend([f"{percent:.1f}% of mapped lawn{floor}",
                       f"{report['planned_cut_swath_union_m2']:.1f} m² planned swath",
                       f"{report['area_within_blade_reach_m2']:.1f} m² within blade reach"])
    figure.text(0.75, 0.85, '\n'.join(counts), fontsize=10, color='#243448', va='top')
    lines = [fill(report['errors'][0], width=34)] if report['errors'] else []
    for row in report['areas'][:11]:
        label = row['name'] or row['id'][:8]
        detail = f"{row['segments']} segments" if row['outcome'] == 'planned' else row.get('kind', row['outcome']).replace('_', ' ')
        lines.append(f'{label}\n{detail}')
    figure.text(0.75, 0.71, '\n\n'.join(lines), fontsize=9, color='#243448', va='top')
    legend = [Patch(color='#dcebdc', label='Raster free space'),
              Line2D([], [], color=colors['mow'], label='Mowing boundary'),
              Line2D([], [], color=colors['nav'], linestyle=':', label='Navigation boundary'),
              Line2D([], [], color=colors['obstacle'], label='Obstacle boundary'),
              Line2D([], [], color='#2d51a4', label='Accepted Slic3r path'),
              Line2D([], [], color='#243448', marker='D', linestyle='none', label='Selected dock')]
    if omitted:
        legend.append(Line2D([], [], color='#9b5b95', linestyle='--', label='Excluded invalid outline'))
    figure.legend(handles=legend, loc='lower center', ncols=4, frameon=False, fontsize=9)
    figure.savefig(path)


def main():
    """Write a report for every map and return failure if any case fails."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--maps', type=Path, default=CORPUS)
    parser.add_argument('--artifacts', type=Path, required=True)
    args = parser.parse_args()
    maps = discover_maps(args.maps)
    if not maps:
        parser.error(f'No */map.json fixtures found in {args.maps}')
    failed = False
    for path in maps:
        output = args.artifacts / path.parent.name
        output.mkdir(parents=True, exist_ok=True)
        report = {'map': path.parent.name, 'areas': [], 'errors': []}
        field, paths, raster = {}, [], {}
        try:
            qualify_map(path, field, report, paths, raster)
        except Exception as error:
            report['errors'].append(f'{type(error).__name__}: {error}')
        image = output / 'coverage-plan.png'
        try:
            plot_map(image, field, report, paths, raster)
        except Exception as error:
            report['errors'].append(f'Map overview could not render the saved geometry: {error}')
            figure = Figure(figsize=(8, 2.5), dpi=140)
            FigureCanvasAgg(figure)
            figure.text(0.05, 0.7, 'Saved-map overview unavailable', fontsize=18, weight='bold')
            figure.text(0.05, 0.42, 'See coverage-plan.json for the map and its qualification results.')
            figure.savefig(image)
        (output / 'coverage-plan.json').write_text(json.dumps(report, indent=2, allow_nan=False, ensure_ascii=False) + '\n')
        failed |= bool(report['errors'])
        print(f"{path.parent.name}: {sum(area['outcome'] == 'planned' for area in report['areas'])} accepted plans, "
              f"{len(report['errors'])} errors. {output / 'coverage-plan.json'}", flush=True)
    return int(failed)


if __name__ == '__main__':
    raise SystemExit(main())
