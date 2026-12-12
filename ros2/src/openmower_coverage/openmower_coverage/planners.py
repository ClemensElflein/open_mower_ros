"""Providers with no dependency on ROS middleware."""

import math
import subprocess
import time

from shapely.affinity import rotate
from shapely.geometry import LineString
from shapely.ops import unary_union

from .geometry import MAX_SAMPLES, MAX_SEGMENTS, angle_error, polygons, requested_area


#: Slic3r revision and adapter version used to distinguish generated plans.
SLIC3R_VERSION = '026c1380e0ad12176dd2fc8cdf8f6f181deeb071/openmower-2'
#: Version of the example linear fill algorithm included in plan identities.
EXAMPLE_VERSION = '1'


class PlanCanceled(RuntimeError):
    """Signal explicit goal cancellation separately from expiry or planning failure."""
    pass


def check_running(canceled, deadline):
    """Raise on cancellation or expiry of the monotonic deadline in seconds."""
    if canceled():
        raise PlanCanceled('coverage request canceled')
    if time.monotonic() >= deadline:
        raise TimeoutError('coverage request expired')


def prepare_area(outline, holes, clearance):
    """Inset the unobstructed area by the requested clearance plus one millimetre."""
    boundary, exclusions = requested_area(outline, holes)
    center_area = boundary.difference(unary_union(exclusions)).buffer(-(clearance + 0.001), quad_segs=32)
    if center_area.is_empty:
        raise ValueError('area is too narrow for the mower clearance')
    return center_area


def _ring_input(ring):
    """Encode a vertex count and XY pairs without the repeated closing vertex."""
    coordinates = list(ring.coords)[:-1]
    return f'{len(coordinates)} ' + ' '.join(f'{x:.17g} {y:.17g}' for x, y in coordinates)


def _slic3r_input(area, settings):
    """Serialize settings and polygon rings after accounting for the clearance inset."""
    islands = polygons(area)
    outside = max(0.0, settings.outer_offset - settings.clearance)
    lines = [' '.join(str(value) for value in (
        settings.fill_type, math.remainder(settings.angle, math.tau), settings.spacing, outside,
        settings.outline_count, settings.overlap_count, int(settings.skip_area), int(settings.skip_holes),
        int(settings.skip_fill), len(islands)))]
    for polygon in islands:
        lines.extend((_ring_input(polygon.exterior), str(len(polygon.interiors))))
        lines.extend(_ring_input(ring) for ring in polygon.interiors)
    return '\n'.join(lines) + '\n'


def run_worker(worker, source, canceled, deadline, name):
    """Return planner output, killing an unfinished worker on cancellation or timeout."""
    with subprocess.Popen([worker], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                          stderr=subprocess.PIPE, text=True) as process:
        try:
            supplied = source
            while True:
                check_running(canceled, deadline)
                try:
                    output, error = process.communicate(supplied, timeout=0.1)
                    break
                except subprocess.TimeoutExpired:
                    supplied = None
            check_running(canceled, deadline)
        finally:
            if process.poll() is None:
                process.kill()
        if process.returncode:
            raise ValueError(f'{name} failed: {error.strip()[:300]}')
    return output


def plan_slic3r(worker, outline, holes, settings, canceled, deadline):
    """Request pivot-capable paths and return each polyline with its outline flag."""
    if settings.min_turn_radius > 0.0 or not settings.pivot:
        raise ValueError('Slic3r requires a pivot-capable profile with no minimum turn radius')
    area = prepare_area(outline, holes, settings.clearance)
    source = _slic3r_input(area, settings)
    output = run_worker(worker, source, canceled, deadline, 'Slic3r')
    lines = []
    for line in output.splitlines():
        outline, point_count, *coordinates = line.split()
        n = int(point_count)
        if (outline not in ('0', '1') or n < 2 or n > MAX_SAMPLES
                or len(coordinates) != 2 * n or len(lines) >= MAX_SEGMENTS):
            raise ValueError('Slic3r returned an invalid polyline')
        values = list(map(float, coordinates))
        lines.append((list(zip(values[::2], values[1::2])), outline == '1'))
    return lines


def _line_parts(geometry):
    """Extract linear swaths from a clipped row, ignoring point contacts."""
    if geometry.is_empty:
        return []
    if geometry.geom_type == 'LineString':
        return [geometry]
    return [part for part in getattr(geometry, 'geoms', ()) if part.geom_type == 'LineString']


def plan_example(outline, holes, settings, canceled, deadline):
    """Clip parallel rows to the inset area and reverse travel on alternating rows."""
    if (settings.fill_type != 0 or settings.skip_fill or
            (settings.outline_count and not (settings.skip_area and settings.skip_holes))):
        raise ValueError('example provider supports linear fill with area and obstacle outlines disabled')
    clearance = max(settings.clearance, settings.outer_offset)
    region = rotate(prepare_area(outline, holes, clearance), -settings.angle, origin=(0, 0), use_radians=True)
    min_x, min_y, max_x, max_y = region.bounds
    rows = math.ceil((max_y - min_y) / settings.spacing)
    if rows > MAX_SEGMENTS:
        raise ValueError('example provider row count exceeds the supported limit')
    lines = []
    for index in range(rows):
        check_running(canceled, deadline)
        y = min_y + (index + 0.5) * settings.spacing
        swath = LineString([(min_x - 1.0, y), (max_x + 1.0, y)])
        clipped = sorted(_line_parts(region.intersection(swath)), key=lambda part: part.bounds)
        if index % 2:
            clipped.reverse()
        for part in clipped:
            points = list(rotate(part, settings.angle, origin=(0, 0), use_radians=True).coords)
            if index % 2:
                points.reverse()
            if part.length >= 0.02:
                lines.append((points, False))
                if len(lines) > MAX_SEGMENTS:
                    raise ValueError('example provider segment count exceeds the supported limit')
    return lines


def split_at_sharp_turns(points):
    """Preserve each vertex while giving independently executed legs an incoming and outgoing heading."""
    start = 0
    for index in range(1, len(points) - 1):
        previous, current, following = points[index - 1:index + 2]
        incoming = math.atan2(current[1] - previous[1], current[0] - previous[0])
        outgoing = math.atan2(following[1] - current[1], following[0] - current[0])
        if angle_error(incoming, outgoing) > math.pi / 6:
            yield points[start:index + 1]
            start = index
    yield points[start:]


def sample_line(points, spacing=0.10, sample_limit=MAX_SAMPLES):
    """Subdivide each edge to the requested maximum spacing in metres within the sample budget."""
    # Preserve original vertices and subdivide edges. Interpolation across a corner
    # can cut inward across an obstacle even when the original polyline is legal.
    samples = [points[0]]
    for start, end in zip(points, points[1:]):
        distance = math.dist(start, end)
        if not math.isfinite(distance):
            raise ValueError('planner path contains a nonfinite position')
        if distance < 1e-6:
            continue
        count = math.ceil(distance / spacing)
        if len(samples) + count > sample_limit:
            raise ValueError('planner path exceeds the sample limit')
        for index in range(1, count):
            t = index / count
            samples.append((start[0] + (end[0] - start[0]) * t, start[1] + (end[1] - start[1]) * t))
        samples.append(end)
    return samples
