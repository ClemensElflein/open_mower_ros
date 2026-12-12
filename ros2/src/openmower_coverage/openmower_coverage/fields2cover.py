"""Linear swaths from the Fields2Cover 2.1.1 library."""

import math
from itertools import groupby

from shapely import to_wkt

from .geometry import MAX_SAMPLES, MAX_SEGMENTS, polygons
from .planners import check_running, prepare_area, run_worker


#: Library and swath adapter version included in coverage plan identities.
VERSION = '2.1.1/openmower-swaths-1'


def plan_fields2cover(worker, outline, holes, settings, canceled, deadline):
    """Validate linear swaths from the worker and order them in alternating field rows."""
    settings.validate()
    if settings.fill_type != 0 or settings.skip_fill:
        raise ValueError('Fields2Cover trial supports linear fill only')
    if settings.outline_count and not (settings.skip_area and settings.skip_holes):
        raise ValueError('Fields2Cover trial requires area and obstacle outlines disabled')
    if settings.spacing > settings.cut_width:
        raise ValueError('Fields2Cover swath spacing exceeds cut width')
    if not settings.pivot or settings.min_turn_radius > 0.0:
        raise ValueError('Fields2Cover trial uses pivot-capable Nav2 transit with no minimum turn radius')

    check_running(canceled, deadline)
    center_area = prepare_area(outline, holes, max(settings.clearance, settings.outer_offset))
    islands = polygons(center_area)
    angle = math.remainder(settings.angle, math.tau)
    cosine, sine = math.cos(angle), math.sin(angle)
    lines = [f'{angle:.17g} {settings.spacing:.17g} {len(islands)}']
    rows = 0
    for polygon in islands:
        check_running(canceled, deadline)
        min_x, min_y, max_x, max_y = polygon.bounds
        rows += math.ceil((abs(sine) * (max_x - min_x) + abs(cosine) * (max_y - min_y)) / settings.spacing)
        if rows > MAX_SEGMENTS:
            raise ValueError('Fields2Cover row count exceeds the supported limit')
        lines.append(to_wkt(polygon, rounding_precision=9))
    output = run_worker(worker, '\n'.join(lines) + '\n', canceled, deadline, 'Fields2Cover')

    # The library clips each swath to a cell. Order the pieces by field row and
    # position so no GEOS component iteration order is part of a saved plan.
    candidates = []
    count = 0
    for line in output.splitlines():
        check_running(canceled, deadline)
        size_text, *coordinates = line.split()
        size = int(size_text)
        count += size
        if size < 2 or len(coordinates) != 2 * size or count > MAX_SAMPLES or len(candidates) >= MAX_SEGMENTS:
            raise ValueError('Fields2Cover returned an invalid swath')
        values = list(map(float, coordinates))
        if not all(map(math.isfinite, values)):
            raise ValueError('Fields2Cover returned nonfinite positions')
        points = list(zip(values[::2], values[1::2]))
        across = [-sine * x + cosine * y for x, y in points]
        if max(across) - min(across) > 2e-6:
            raise ValueError('Fields2Cover returned a path inconsistent with the requested swath angle')
        start = cosine * points[0][0] + sine * points[0][1]
        end = cosine * points[-1][0] + sine * points[-1][1]
        if abs(end - start) < 0.02:
            continue
        if start > end:
            points.reverse()
        candidates.append((round(across[0], 7), min(start, end), points))

    result = []
    groups = sorted(candidates)
    # Adjacent pieces in a row remain separate cuts. Each repositioning belongs
    # to the mission's blade-off transit controller.
    for index, (_, entries) in enumerate(groupby(groups, key=lambda entry: entry[0])):
        row = [points for _, _, points in entries]
        if index % 2:
            row = [points[::-1] for points in reversed(row)]
        result.extend((points, False) for points in row)
    return result
