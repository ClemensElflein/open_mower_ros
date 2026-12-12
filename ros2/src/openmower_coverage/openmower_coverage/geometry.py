"""Independent checks on coverage geometry and continuous swept clearance."""

import hashlib
import json
import math
from dataclasses import dataclass

from shapely.geometry import LineString, MultiPoint, Polygon
from shapely.ops import unary_union

from openmower_map.geometry import active_shapes, checked_polygon
from openmower_map.storage import ring_points


#: Maximum number of pose samples across a complete coverage plan.
MAX_SAMPLES = 250_000
#: Combined vertex budget for a requested outline and all exclusion rings.
MAX_VERTICES = 100_000
#: Upper bound on separate paths in one plan, including splits at corners.
MAX_SEGMENTS = 10_000
#: Metres of rounding tolerance for map outlines and path clearance checks.
COORDINATE_TOLERANCE = 2e-5
#: Default allowance in metres for deviation from the planned centreline.
TRACKING_MARGIN = 0.13


@dataclass(frozen=True)
class Settings:
    """Coverage pattern and motion constraints, with distances in metres and angles in radians."""

    fill_type: int
    angle: float
    spacing: float
    outer_offset: float
    outline_count: int
    overlap_count: int
    skip_area: bool
    skip_holes: bool
    skip_fill: bool
    reverse: bool
    pivot: bool
    min_turn_radius: float
    cut_width: float
    clearance_radius: float
    tracking_margin: float = TRACKING_MARGIN

    @property
    def clearance(self):
        """Minimum cutting centreline clearance for the deck, chassis and tracking error."""
        return max(self.cut_width / 2.0, self.clearance_radius) + self.tracking_margin

    def validate(self):
        """Reject nonfinite or unsupported dimensions, fill patterns and outline counts."""
        for value in (self.angle, self.spacing, self.outer_offset, self.min_turn_radius,
                      self.cut_width, self.clearance_radius, self.tracking_margin):
            if not math.isfinite(value):
                raise ValueError('coverage settings must be finite')
        if self.fill_type not in (0, 1) or not 0.02 <= self.spacing <= 10.0:
            raise ValueError('coverage requires a known fill type and a supported spacing')
        if not 0 <= self.overlap_count <= self.outline_count <= 255 or not -1.0 <= self.outer_offset <= 100.0:
            raise ValueError('coverage outline count, overlap or offset is unsupported')
        if (self.min_turn_radius < 0.0 or not 0.0 < self.cut_width <= 10.0 or
                not 0.0 < self.clearance_radius <= 10.0 or not 0.0 < self.tracking_margin <= 10.0):
            raise ValueError('coverage requires a positive cut width and clearance radius')


def polygons(geometry):
    """Return polygon components in a deterministic order, breaking bounds ties by geometry."""
    if geometry.is_empty:
        return []
    if geometry.geom_type == 'Polygon':
        return [geometry]
    return sorted((part for part in geometry.geoms if part.geom_type == 'Polygon'),
                  key=lambda part: (part.bounds, part.wkb))


def is_mowing_area(area):
    """Check whether an area is active and eligible for mowing under map defaults."""
    properties = area.get('properties', {})
    return (properties.get('type') == 'mow' and properties.get('active', True)
            and properties.get('mowable', True))


def obstacle_cut_exclusions(obstacles):
    """Flatten obstacles into solid exclusions for the coverage provider."""
    # An obstacle can have an interior hole in the authoritative map. The goal's
    # flat list of exclusions cannot carry such nested topology, so reserve it for cutting.
    return [Polygon(polygon.exterior) for exclusion in obstacles for polygon in polygons(exclusion)]


def requested_area(outline, holes):
    """Check vertex bounds and return the boundary and conservative exclusion polygons."""
    if sum(map(len, holes)) + len(outline) > MAX_VERTICES:
        raise ValueError('coverage geometry is too large')
    if not all(math.isfinite(x) and math.isfinite(y) and abs(x) <= 10_000 and abs(y) <= 10_000
               for ring in [outline, *holes] for x, y in ring):
        raise ValueError('coverage vertices exceed the supported coordinate range')
    boundary = checked_polygon(outline, 'coverage outline')
    exclusions = [_exclusion(ring) for ring in holes]
    return boundary, exclusions


def _exclusion(ring):
    """Return a valid obstacle polygon or fall back to its convex hull."""
    # The vector map may contain a self-crossing obstacle. Its hull bounds
    # every possible interior and is the same conservative extent used by the map server.
    if len(ring) < 3:
        raise ValueError('coverage exclusion requires at least three vertices')
    polygon = Polygon(ring)
    if polygon.is_valid and polygon.area > 0.0:
        return polygon
    hull = MultiPoint(ring).convex_hull
    if hull.geom_type != 'Polygon':
        raise ValueError('coverage exclusion has no safe polygon extent')
    return hull


def authorize_area(document, area_id, outline, holes):
    """Match the request to the active map and return cut, drive and provider geometries."""
    requested_outline, requested_exclusions = requested_area(outline, holes)
    area = next((entry for entry in document['areas'] if entry['id'] == area_id), None)
    if area is None:
        raise ValueError('coverage area is absent from the current map')
    if not is_mowing_area(area):
        raise ValueError('coverage area is outside the active mowing set')
    cut_outline = checked_polygon(ring_points(area['outline']), f'area {area_id}')
    if (not cut_outline.buffer(COORDINATE_TOLERANCE).covers(requested_outline) or
            not requested_outline.buffer(COORDINATE_TOLERANCE).covers(cut_outline)):
        raise ValueError('requested outline differs from the current map')
    driving, obstacles = active_shapes(document, [])
    driving = unary_union(driving).difference(unary_union(obstacles))
    clipped = unary_union(obstacle_cut_exclusions(obstacles) + requested_exclusions).intersection(cut_outline)
    cut_area = cut_outline.difference(clipped)
    provider_holes = [list(part.exterior.coords)[:-1] for part in polygons(clipped)]
    return cut_area, driving, provider_holes


def validate_path(samples, zone, clearance, direction, settings):
    """Check continuous clearance, travel direction, headings and turn constraints."""
    if len(samples) < 2 or not all(all(math.isfinite(value) for value in sample) for sample in samples):
        raise ValueError('provider returned an empty or nonfinite path')
    if direction not in (-1, 1) or (direction == -1 and not settings.reverse):
        raise ValueError('provider returned a prohibited driving direction')
    line = LineString([(x, y) for x, y, _ in samples])
    if zone.is_empty or not zone.covers(line) or line.distance(zone.boundary) < clearance - COORDINATE_TOLERANCE:
        raise ValueError('provider path lacks swept clearance in the authorized region')
    previous_heading = None
    previous_start = None
    for start, end in zip(samples, samples[1:]):
        dx, dy = end[0] - start[0], end[1] - start[1]
        if math.hypot(dx, dy) < 1e-6:
            raise ValueError('provider returned consecutive duplicate path positions')
        heading = math.atan2(dy, dx) + (math.pi if direction == -1 else 0.0)
        if angle_error(heading, start[2]) > 0.15:
            raise ValueError('provider pose heading disagrees with the driving direction')
        if previous_start is not None and (not settings.pivot or settings.min_turn_radius > 0.0):
            turn = angle_error(heading, previous_heading)
            span = math.hypot(end[0] - previous_start[0], end[1] - previous_start[1])
            # Menger curvature of three consecutive samples is 2*sin(turn)/span.
            # The angle limit also rejects reversals and undersampled sharp corners.
            if (turn > 0.25 or span < 1e-6 or
                    (settings.min_turn_radius == 0.0 and turn > 1e-6) or
                    2.0 * math.sin(turn) * settings.min_turn_radius > span * (1.0 + 1e-6)):
                raise ValueError('provider path has an unsupported turn for this minimum radius')
        previous_heading = heading
        previous_start = start
    if angle_error(previous_heading, samples[-1][2]) > 0.15:
        raise ValueError('provider endpoint heading disagrees with the driving direction')


def angle_error(a, b):
    """Return the unsigned shortest angular separation in radians."""
    return abs(math.remainder(a - b, math.tau))


def stable_id(value):
    """Hash canonical JSON so dictionary order cannot affect the identifier."""
    payload = json.dumps(value, ensure_ascii=False, allow_nan=False, sort_keys=True, separators=(',', ':'))
    return hashlib.sha256(payload.encode()).hexdigest()
