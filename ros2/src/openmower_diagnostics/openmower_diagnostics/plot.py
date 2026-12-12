"""Render the sanitized report geometry for local owner review."""

from math import cos, sin


def footprint_svg(report):
    """Return an SVG preview of the report map, plan, measured trace and dock headings."""
    areas = report['map']['areas']
    docks = report['map']['docks']
    plan = report['plan']
    trace = report['trace']
    rings = [ring for area in areas for ring in [area['boundary'], *area['holes']]]
    points = ([p for ring in rings for p in ring] + [dock['point'] for dock in docks] +
              [p for segment in plan for p in segment['points']] + [sample['point'] for sample in trace])
    xs, ys = zip(*points)
    scale = min(780 / max(0.1, max(xs) - min(xs)), 500 / max(0.1, max(ys) - min(ys)))
    left, top = min(xs), max(ys)

    def xy(p):
        """Scale a map point into the preview and invert the vertical axis for SVG."""
        return f'{20 + (p[0] - left)*scale:.2f},{20 + (top - p[1])*scale:.2f}'

    def polygon(run):
        """Encode a boundary or hole as a closed SVG subpath."""
        return 'M ' + ' L '.join(xy(point) for point in run) + ' Z'

    def line(run, color):
        """Draw an open polyline for a planned path, trace or dock heading."""
        point_list = ' '.join(xy(point) for point in run)
        return f'<polyline points="{point_list}" fill="none" stroke="{color}" stroke-width="2"/>'

    svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="820" height="580" viewBox="0 0 820 580">',
           '<title>Local preview of transformed OpenMower report</title>',
           '<rect width="820" height="580" fill="#ffffff"/>']
    for area in areas:
        outline = ' '.join(polygon(ring) for ring in [area['boundary'], *area['holes']])
        fill = {'mow': '#e3efda', 'navigation': '#e4eef0', 'obstacle': '#f7dace'}[area['kind']]
        svg.append(f'<path d="{outline}" fill="{fill}" fill-rule="evenodd" stroke="#394640" stroke-width="1"/>')
    for segment in plan:
        svg.append(line(segment['points'], '#8791aa' if segment['kind'] == 'transit' else '#4c57ac'))
    if trace:
        svg.append(line([sample['point'] for sample in trace], '#a22735'))
    for dock in docks:
        x, y = dock['point']
        cx, cy = xy(dock['point']).split(',')
        svg.append(f'<circle cx="{cx}" cy="{cy}" r="5" fill="#28322f"/>')
        svg.append(line([[x, y], [x + 12*cos(dock['heading'])/scale, y + 12*sin(dock['heading'])/scale]], '#28322f'))
    svg.append('<text x="20" y="557" fill="#28322f" font-family="sans-serif" font-size="15">'
               'Boundary and holes   ·   Blue: planned path   ·   Red: driven trace   ·   Dot: dock</text></svg>')
    return '\n'.join(svg).encode() + b'\n'
