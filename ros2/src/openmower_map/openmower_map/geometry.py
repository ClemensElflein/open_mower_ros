"""Free space is the union of active driving areas minus obstacles and holes."""

import math
from dataclasses import dataclass

import numpy as np
import shapely
from shapely.geometry import MultiPoint, Polygon
from shapely.ops import unary_union

from .storage import ring_points


#: Active area types whose outlines contribute to free space.
DRIVABLE_TYPES = ('mow', 'nav')
#: Cell budget checked before allocating the occupancy grid.
MAX_GRID_CELLS = 8_000_000


def checked_polygon(points, name):
    """Build a valid polygon with positive area or raise an error naming the feature."""
    if len(points) < 3:
        raise ValueError(f'{name}: polygon requires at least three vertices')
    polygon = Polygon(points)
    if polygon.is_empty or not polygon.is_valid or polygon.area <= 0.0:
        raise ValueError(f'{name}: {shapely.is_valid_reason(polygon)}')
    return polygon


def _map_polygon(points, name, exclusion, diagnostics):
    """In diagnostic mode, omit invalid free space and enclose malformed obstacles."""
    try:
        return checked_polygon(points, name)
    except ValueError as error:
        if diagnostics is None:
            raise
        if exclusion:
            hull = MultiPoint(points).convex_hull
            if hull.geom_type != 'Polygon':
                raise ValueError(f'{error}; exclusion has no safe polygon extent') from error
            diagnostics.append(f'{error}; occupied extent expanded to its convex hull')
            return hull
        diagnostics.append(f'{error}; area omitted from free space')
        return None


def active_shapes(document, diagnostics=None):
    """Collect active driving polygons and exclusions, treating holes by parent type."""
    driving = []
    obstacles = []
    for area in document['areas']:
        properties = area.get('properties', {})
        area_type = properties.get('type', 'draft')
        if not properties.get('active', True) or area_type not in (*DRIVABLE_TYPES, 'obstacle'):
            continue
        label = area['id']
        exclusion = area_type == 'obstacle'
        outline = _map_polygon(ring_points(area['outline']), label, exclusion, diagnostics)
        if exclusion:
            # A malformed obstacle outline cannot safely grant free space through its holes.
            if Polygon(ring_points(area['outline'])).is_valid:
                holes = [_map_polygon(ring_points(hole), f'{label} hole', False, diagnostics)
                         for hole in area.get('holes', [])]
                outline = outline.difference(unary_union(holes))
            obstacles.append(outline)
        else:
            if outline is not None:
                driving.append(outline)
            obstacles.extend(_map_polygon(ring_points(hole), f'{label} hole', True, diagnostics)
                             for hole in area.get('holes', []))
    return driving, obstacles


def approach_obstacle(x, y, yaw):
    """Transform the temporary approach barrier into map coordinates using yaw in radians."""
    cosine = math.cos(yaw)
    sine = math.sin(yaw)
    vertices = ((0.25, 0.1), (-0.1, 0.2), (-0.1, 0.6), (0.7, 0.6),
                (0.7, -0.6), (-0.1, -0.6), (-0.1, -0.2), (0.25, -0.1))
    return Polygon([(x + front * cosine - left * sine, y + front * sine + left * cosine)
                    for front, left in vertices])


@dataclass(frozen=True)
class Raster:
    """Grid origin in metres, cell dimensions, occupancy values and geometry warnings."""

    x: float
    y: float
    width: int
    height: int
    cells: np.ndarray
    diagnostics: tuple[str, ...]


def rasterize(document, resolution=0.05, overlay=None):
    """Build a conservative occupancy grid at the given metres per cell, including the overlay."""
    if not math.isfinite(resolution) or not 0.02 <= resolution <= 0.25:
        raise ValueError('map resolution must be between 0.02 and 0.25 metres')
    diagnostics = []
    driving, obstacles = active_shapes(document, diagnostics)
    if overlay is not None:
        obstacles.append(overlay)
    drive_union = unary_union(driving)
    free_space = drive_union.difference(unary_union(obstacles))
    if drive_union.is_empty:
        x_min, y_min, x_max, y_max = -5.0, -5.0, 5.0, 5.0
    else:
        x_min, y_min, x_max, y_max = drive_union.bounds
        x_min -= 1.0
        y_min -= 1.0
        x_max += 1.0
        y_max += 1.0
    if not all(math.isfinite(value) for value in (x_min, y_min, x_max, y_max)):
        raise ValueError('map extent must be finite')
    x = math.floor(x_min / resolution) * resolution
    y = math.floor(y_min / resolution) * resolution
    width = math.ceil((x_max - x) / resolution)
    height = math.ceil((y_max - y) / resolution)
    if width * height > MAX_GRID_CELLS or width <= 0 or height <= 0:
        raise ValueError('map extent exceeds the occupancy grid limit')
    cells = np.full((height, width), 100, dtype=np.int8)
    if not free_space.is_empty:
        shapely.prepare(free_space)
        columns = x + np.arange(width) * resolution
        # A cell is free only if its entire square lies in free space.
        rows_per_batch = max(1, 16384 // width)
        for start in range(0, height, rows_per_batch):
            rows = y + np.arange(start, min(start + rows_per_batch, height)) * resolution
            squares = shapely.box(columns, rows[:, None], columns + resolution, rows[:, None] + resolution)
            cells[start:start + len(rows)][shapely.covers(free_space, squares)] = 0
    return Raster(x, y, width, height, cells, tuple(diagnostics))


def validate_changed_geometry(document, previous):
    """Strictly check geometry for new or edited active features before saving."""
    old_areas = {area['id']: area for area in previous['areas']}
    changed = [area for area in document['areas'] if old_areas.get(area['id']) != area]
    active_shapes({'areas': changed})
