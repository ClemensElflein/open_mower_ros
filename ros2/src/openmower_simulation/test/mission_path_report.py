"""Compare a mission's accepted coverage plan with its simulated physical travel."""

from collections.abc import Hashable
from dataclasses import dataclass
from itertools import groupby, pairwise
import math

from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.collections import LineCollection
from matplotlib.figure import Figure
from matplotlib.lines import Line2D
from matplotlib.patches import Patch, PathPatch
from matplotlib.path import Path
from shapely import get_parts
from shapely.geometry import LineString, Polygon
from shapely.geometry.base import BaseGeometry
from shapely.geometry.polygon import orient
from shapely.ops import unary_union

from openmower_map.geometry import active_shapes
from openmower_map.storage import EMPTY_MAP, selected_dock, xy


# The fast and Gazebo plants normally report ground truth at least 20 Hz.
# Stay within the same spatial jump limit as the swept-footprint verification.
#: Largest time gap in nanoseconds that a measured path can span.
MAX_POSE_GAP_NS = 100_000_000
#: Largest position change in meters between connected samples.
MAX_POSE_STEP_M = 0.10

#: Fill for mowable ground on both report panels.
LAWN_COLOR = "#edf1e8"
#: Boundary of each lawn polygon.
LAWN_EDGE = "#73816e"
#: Fill for regions excluded by obstacles.
OBSTACLE_COLOR = "#f2d9cf"
#: Outline of excluded regions.
OBSTACLE_EDGE = "#ab644c"
#: Outline of access areas on the yard map.
NAV_COLOR = "#8495a7"
#: Planned cutting segments in the reference panel.
PLAN_COLOR = "#3e5fb2"
#: Planned travel between cutting segments.
PLAN_TRANSIT = "#7b677e"
#: Measured path with confirmed cutting speed.
CUT_COLOR = "#086447"
#: Unique area swept by the cutting deck.
SWATH_COLOR = "#abdbb9"
#: Observed travel with the blade stopped.
TRAVEL_COLOR = "#294668"
#: Travel with missing or ambiguous blade feedback.
UNKNOWN_COLOR = "#9b6400"
#: Boundary of the independently scored target area.
TARGET_COLOR = "#a35a19"
#: Foreground for report labels and annotations.
INK = "#243448"


@dataclass(frozen=True)
class PoseSample:
    """Measured position and blade evidence at a single timestamp. None means unknown cutting state."""

    stamp_ns: int
    x: float
    y: float
    blade_cutting: bool | None
    session: Hashable | None = None

    @property
    def point(self):
        """Return the planar coordinates of this measured pose."""
        return (self.x, self.y)


@dataclass(frozen=True)
class FieldGeometry:
    """Separate cuttable ground, exclusions and access routes in map coordinates."""

    lawn: BaseGeometry
    cut_exclusions: BaseGeometry
    access: BaseGeometry
    dock: tuple[float, float] | None


def field_geometry(field, diagnostics=None):
    """Separate lawn, access and exclusion polygons for plotting and scoring."""
    field = {**EMPTY_MAP, **field}
    mowable, access, exclusions = [], [], []
    if diagnostics is None:
        diagnostics = []
    for area in field["areas"]:
        driving, excluded = active_shapes({"areas": [area]}, diagnostics)
        exclusions.extend(excluded)
        properties = area.get("properties", {})
        kind = properties.get("type")
        if kind == "mow" and properties.get("mowable", True):
            mowable.extend(driving)
        elif kind == "nav":
            access.extend(driving)

    travel_exclusions = unary_union(exclusions)
    # Coverage goals use flat exclusion rings, so they reserve each obstacle's whole exterior.
    cut_exclusions = unary_union([
        Polygon(part.exterior) for exclusion in exclusions for part in get_parts(exclusion)
        if part.geom_type == "Polygon"
    ])
    dock = selected_dock(field)
    return FieldGeometry(
        unary_union(mowable).difference(cut_exclusions), cut_exclusions,
        unary_union(access).difference(travel_exclusions),
        xy(dock["position"]) if dock else None,
    )


def contiguous_runs(samples):
    """Split the trace at invalid samples, time gaps and position jumps."""
    run = []
    for sample in samples:
        if not all(map(math.isfinite, sample.point)):
            if run:
                yield run
                run = []
            continue
        if run:
            previous = run[-1]
            if (previous.session != sample.session
                    or not 0 < sample.stamp_ns - previous.stamp_ns <= MAX_POSE_GAP_NS
                    or math.dist(previous.point, sample.point) >= MAX_POSE_STEP_M):
                yield run
                run = []
        run.append(sample)
    if run:
        yield run


def interval_blade_state(interval):
    """Classify an interval only when both endpoint observations agree."""
    first, second = interval
    if first.blade_cutting == second.blade_cutting:
        return first.blade_cutting
    return None


def measured_paths(samples):
    """Group connected intervals by blade state and retain isolated observations."""
    paths = {True: [], False: [], None: []}
    isolated = []
    for run in contiguous_runs(samples):
        if len(run) == 1:
            isolated.append(run[0].point)
            continue
        for state, intervals in groupby(pairwise(run), key=interval_blade_state):
            first, second = next(intervals)
            paths[state].append([first.point, second.point, *(end.point for _, end in intervals)])
    return paths, isolated


def buffered_swath(paths, lawn, tool_width_m):
    """Clip the union of circular tool swaths to the saved mowable surface."""
    if lawn.is_empty or tool_width_m is None or not (math.isfinite(tool_width_m) and tool_width_m > 0):
        return None
    swaths = [LineString(path).buffer(tool_width_m / 2) for path in paths]
    return unary_union(swaths).intersection(lawn)


def draw_polygons(axes, geometry, *, face, edge, layer, ls="-"):
    """Draw polygon exteriors and holes at the requested plot layer."""
    if geometry.is_empty:
        return
    if geometry.geom_type == "Polygon":
        polygon = orient(geometry, sign=1)
        rings = [Path(ring.coords, closed=True) for ring in [polygon.exterior, *polygon.interiors]]
        axes.add_patch(PathPatch(Path.make_compound_path(*rings), facecolor=face, edgecolor=edge,
                                 linewidth=1.0, linestyle=ls, zorder=layer))
    elif hasattr(geometry, "geoms"):
        for part in geometry.geoms:
            draw_polygons(axes, part, face=face, edge=edge, layer=layer, ls=ls)


def draw_map(axes, field):
    """Render the yard geometry on a common spatial scale."""
    draw_polygons(axes, field.access, face="none", edge=NAV_COLOR, layer=1, ls=":")
    draw_polygons(axes, field.lawn, face=LAWN_COLOR, edge=LAWN_EDGE, layer=2)
    draw_polygons(axes, field.cut_exclusions, face=OBSTACLE_COLOR, edge=OBSTACLE_EDGE, layer=3)
    if field.dock is not None:
        axes.scatter(*field.dock, marker="D", s=40, color=INK, edgecolor="white", zorder=9)
    axes.set_axisbelow(True)
    axes.grid(color="#e6edf2", linewidth=0.8)
    axes.set_aspect("equal", adjustable="box")
    axes.set_xlabel("Map x (m)", color=INK)
    axes.tick_params(labelsize=9, colors=INK)
    for spine in axes.spines.values():
        spine.set_color("#bdcad5")


def draw_paths(axes, paths, color, width, style="-"):
    """Add multiple disjoint paths without drawing lines between them."""
    if not paths:
        return
    axes.add_collection(LineCollection(paths, colors=color, linewidths=width,
                                        linestyles=style, capstyle="round", zorder=6))


def plan_paths(plan):
    """Separate planned cuts from transit paths in the accepted coverage plan."""
    paths = {"cut": [], "transit": []}
    for segment in plan.get("segments", []):
        if segment["kind"] in paths and len(segment["points"]) >= 2:
            paths[segment["kind"]].append(segment["points"])
    return paths


def coverage_ratio(swath, region):
    """Return the intersection area and percentage of the region covered."""
    if swath is None or region is None or region.area == 0:
        return None, None
    area = swath.intersection(region).area
    # GEOS can round the area of an intersection a few ulps above its operands.
    return area, 100 * min(area / region.area, 1.0)


def write_path_report(path, *, field, plan, samples, tool_width_m, scenario, outcome, target=None,
                      evidence_status=None, target_required_percent=None, view_bounds=None, credited=None):
    """Write a headless PNG and return the measurements displayed in it."""
    diagnostics = []
    field = field_geometry(field or {}, diagnostics)
    planned = plan_paths(plan or {})
    observed, isolated = measured_paths(samples)
    swath = None
    if observed[True] or observed[False]:
        swath = buffered_swath(observed[True], field.lawn, tool_width_m)
    planned_swath = buffered_swath(planned["cut"], field.lawn, tool_width_m) if planned["cut"] else None
    if target is not None:
        target = target.intersection(field.lawn)
    lawn_area = field.lawn.area if not field.lawn.is_empty else None
    cut_area = swath.area if swath is not None else None
    coverage_fraction = min(cut_area / lawn_area, 1.0) if cut_area is not None and lawn_area else None
    coverage = 100 * coverage_fraction if coverage_fraction is not None else None
    planned_area, planned_percent = coverage_ratio(swath, planned_swath)
    target_area, target_percent = coverage_ratio(swath, target)
    totals = {
        "map_geometry_diagnostics": diagnostics,
        "saved_lawn_area_m2": lawn_area,
        "observed_cut_area_m2": cut_area,
        "observed_lawn_coverage_fraction": coverage_fraction,
        "observed_lawn_coverage_percent": coverage,
        "planned_cut_area_m2": planned_swath.area if planned_swath is not None else None,
        "observed_planned_cut_area_m2": planned_area,
        "planned_cut_attained_percent": planned_percent,
        "target_area_m2": target.area if target is not None else None,
        "observed_target_cut_area_m2": target_area,
        "target_cut_percent": target_percent,
        "target_required_percent": target_required_percent,
    }
    for label, state in (("cutting", True), ("non_cutting", False), ("unknown_blade", None)):
        totals[f"{label}_travel_m"] = sum(math.dist(a, b) for route in observed[state] for a, b in pairwise(route))

    figure = Figure(figsize=(12, 7.3), dpi=150, facecolor="#f7f9fb")
    FigureCanvasAgg(figure)
    plan_axes, observed_axes = figure.subplots(1, 2, sharex=True, sharey=True)
    figure.subplots_adjust(left=0.075, right=0.97, bottom=0.24, top=0.75, wspace=0.19)
    figure.text(0.055, 0.925, "Mowing path and coverage", fontsize=25, color=INK, weight="bold")
    figure.text(0.055, 0.878, f"{scenario}  ·  {outcome}", fontsize=11, color=INK)
    if evidence_status:
        figure.text(0.055, 0.835, evidence_status, fontsize=10, color=INK)
    summary = "Estimated cut swath / saved mowable area"
    if credited:
        coverage_value = (f"{credited['bounded_credited_overlap_percent']:.1f}%  ·  "
                          f"{credited['bounded_observed_credited_swath_m2']:.2f} / "
                          f"{credited['bounded_planned_swath_m2']:.2f} m²")
        passes = len(credited["bounded_credited_passes"])
        summary = f"Measured overlap on {passes} verified {'pass' if passes == 1 else 'passes'}"
    elif coverage is not None:
        coverage_value = f"{coverage:.1f}%  ·  {cut_area:.2f} / {lawn_area:.2f} m²"
    else:
        coverage_value = "Coverage unavailable"
    figure.text(0.945, 0.925, coverage_value, ha="right", fontsize=16, color=CUT_COLOR, weight="bold")
    figure.text(0.945, 0.878, summary, ha="right", fontsize=10, color=INK)
    attained = []
    if credited and coverage is not None:
        attained.append(f"{coverage:.1f}% of saved lawn")
    if planned_percent is not None:
        label = "full area plan" if credited else "planned swath"
        attained.append(f"{planned_percent:.1f}% of {label}")
    if target_percent is not None:
        target_caption = f"{target_percent:.1f}% of interior target"
        if target_required_percent is not None:
            target_caption += f" ({target_required_percent:g}% required)"
        attained.append(target_caption)
    elif target_required_percent is not None:
        attained.append(f"Interior target ({target_required_percent:g}% required)")
    if attained:
        figure.text(0.945, 0.835, "  ·  ".join(attained), ha="right", fontsize=10, color=INK)

    for axes, title in ((plan_axes, "Accepted coverage plan"), (observed_axes, "Simulator ground truth")):
        draw_map(axes, field)
        axes.set_title(title, loc="left", color=INK, fontsize=14, fontweight="bold", pad=12)
    plan_axes.set_ylabel("Map y (m)", color=INK)
    draw_paths(plan_axes, planned["cut"], PLAN_COLOR, 1.5, "--")
    draw_paths(plan_axes, planned["transit"], PLAN_TRANSIT, 1.2, ":")
    if swath is not None:
        draw_polygons(observed_axes, swath, face=SWATH_COLOR, edge="none", layer=4)
    if target is not None:
        draw_polygons(observed_axes, target, face="none", edge=TARGET_COLOR, layer=5, ls="--")
    draw_paths(observed_axes, observed[False], TRAVEL_COLOR, 1.4)
    draw_paths(observed_axes, observed[None], UNKNOWN_COLOR, 1.3, ":")
    draw_paths(observed_axes, observed[True], CUT_COLOR, 1.5)
    if isolated:
        observed_axes.scatter(*zip(*isolated), s=12, color=UNKNOWN_COLOR, zorder=8)
    if not any(planned.values()):
        plan_axes.text(0.5, 0.53, "No coverage plan recorded", ha="center", transform=plan_axes.transAxes, color=INK)
    if not any(observed.values()) and not isolated:
        observed_axes.text(0.5, 0.53, "No ground-truth poses recorded", ha="center",
                           transform=observed_axes.transAxes, color=INK)
    for axes in (plan_axes, observed_axes):
        axes.autoscale_view()
        axes.margins(0.07)
    if view_bounds is not None:
        xmin, ymin, xmax, ymax = view_bounds
        plan_axes.set(xlim=(xmin, xmax), ylim=(ymin, ymax))

    legend = [
        Patch(facecolor=LAWN_COLOR, edgecolor=LAWN_EDGE, label="Saved mowable area"),
        Patch(facecolor=OBSTACLE_COLOR, edgecolor=OBSTACLE_EDGE, label="Excluded from cutting"),
        Line2D([], [], color=NAV_COLOR, linestyle=":", label="Access boundary"),
        Line2D([], [], color=INK, marker="D", linestyle="none", label="Dock"),
        Line2D([], [], color=PLAN_COLOR, linestyle="--", label="Planned cut"),
        Line2D([], [], color=PLAN_TRANSIT, linestyle=":", label="Planned transit"),
        Patch(facecolor=SWATH_COLOR, label="Observed cut swath"),
        Line2D([], [], color=CUT_COLOR, label="Cutting centerline"),
        Line2D([], [], color=TRAVEL_COLOR, label="Blade stopped"),
        Line2D([], [], color=UNKNOWN_COLOR, linestyle=":", label="Unknown blade state or isolated pose"),
    ]
    if target is not None and not target.is_empty:
        legend.append(Line2D([], [], color=TARGET_COLOR, linestyle="--", label="Interior coverage target"))
    figure.legend(handles=legend, loc="lower center", bbox_to_anchor=(0.5, 0.071),
                  ncols=(len(legend) + 1) // 2, frameon=False, labelcolor=INK, fontsize=9, columnspacing=1.4)
    figure.text(0.5, 0.043, "Swath uses tool width and measured cutting RPM at both ends of each pose interval. "
                "Coverage excludes obstacles and map holes.", ha="center", color=INK, fontsize=9)
    figure.savefig(path, format="png")
    return totals
