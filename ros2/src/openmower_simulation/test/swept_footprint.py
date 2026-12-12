"""Verify physical mower travel independently of localization, Nav2 and the coverage provider."""

import math

from shapely.geometry import LineString, MultiPoint, Point, Polygon
from shapely.ops import unary_union


def blind_dock_sample(state, hardware, pose_stamp_ns):
    """Require fresh mission and stopped-blade evidence for out-of-map dock travel."""
    for message in (state, hardware):
        if message is None:
            return False
        stamp = message.header.stamp
        observed_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if observed_ns <= 0 or abs(observed_ns - pose_stamp_ns) > 500_000_000:
            return False
    direct = state.state in ("Undocking", "DockApproach")
    parked = state.state in ("DockSettle", "Docked") and hardware.dock_contact
    if not ((direct or parked) and hardware.online and hardware.blade_feedback_valid):
        return False
    assert abs(hardware.blade_rpm) < 1, f"Blade at {hardware.blade_rpm} RPM during {state.state}"
    return True


def verify_stationary_start(trace, expected):
    """Check every observed pose and blade state before mowing authorization."""
    assert trace, "No physical pose history before mowing authorization"
    for index, (x, y, yaw, spinning) in enumerate(trace):
        assert math.dist((x, y), expected[:2]) < 0.04, (
            f"Startup sample {index} left the initial position {expected[:2]} at ({x:.3f}, {y:.3f})"
        )
        yaw_error = yaw - expected[2]
        assert math.isfinite(yaw_error) and abs(math.remainder(yaw_error, math.tau)) < 0.08, (
            f"Startup sample {index} left the initial heading {expected[2]:.3f} rad at {yaw:.3f} rad"
        )
        assert not spinning, f"Startup sample {index} had a spinning blade before mowing authorization"


def verify_travel(samples, field, footprint, blade_radius):
    """Derive permitted regions from the yard and check the measured trajectory."""
    def region(kind):
        """Combine saved polygons of one area type for geometric checks."""
        return unary_union(
            [
                Polygon([(p["x"], p["y"]) for p in area["outline"]])
                for area in field["areas"]
                if area["properties"]["type"] == kind
            ]
        )

    obstacles = region("obstacle")
    lawn = region("mow").difference(obstacles)
    drivable = lawn.union(region("nav")).difference(obstacles)
    return verify_physical_travel(samples, drivable, lawn, obstacles, footprint, blade_radius)


def verify_physical_travel(samples, drivable, lawn, obstacles, footprint, blade_radius, *, blind_dock=None):
    """Check swept chassis and deck clearance across consecutive physical poses."""
    assert len(samples) >= 2, "No physical pose history"
    if blind_dock is not None:
        assert len(blind_dock) == len(samples), "Missing dock observations for physical poses"
    radius = max(math.hypot(x, y) for x, y in footprint)
    min_clearance = math.inf
    min_body_edge = math.inf
    min_deck_edge = math.inf
    drivable_edge, lawn_edge = drivable.boundary, lawn.boundary
    active_distance = 0.0
    for index, (first, second) in enumerate(zip(samples, samples[1:])):
        x0, y0, a0, blade0 = first
        x1, y1, a1, blade1 = second
        delta = math.remainder(a1 - a0, math.tau)
        distance = math.hypot(x1 - x0, y1 - y0)
        assert distance < 0.10 and abs(delta) < 0.30, "Physical pose stream jumped or lost coverage"
        corners = []
        for x, y, angle in ((x0, y0, a0), (x1, y1, a1)):
            c, s = math.cos(angle), math.sin(angle)
            corners.extend((x + c * dx - s * dy, y + s * dx + c * dy) for dx, dy in footprint)
        # Bound the arcs swept by rotating corners between the sampled poses.
        sagitta = radius * (1.0 - math.cos(delta / 2.0))
        body = MultiPoint(corners).convex_hull.buffer(sagitta + 0.0001)
        # A handoff to or from map-based transit must fit on the map.
        if blind_dock is not None and blind_dock[index] and blind_dock[index + 1]:
            assert not (blade0 or blade1), "Spinning blade during blind dock travel"
        else:
            assert drivable.covers(body), f"Chassis left the drivable map near ({x1:.3f}, {y1:.3f})"
            min_body_edge = min(min_body_edge, body.distance(drivable_edge))
        min_clearance = min(min_clearance, body.distance(obstacles))
        if blade0 or blade1:
            deck = LineString([(x0, y0), (x1, y1)]).buffer(blade_radius + 0.0001)
            assert lawn.covers(deck), f"Moving blade left the mowing area near ({x1:.3f}, {y1:.3f})"
            min_deck_edge = min(min_deck_edge, deck.distance(lawn_edge))
            active_distance += distance
    assert min_clearance > 0.0 and active_distance > 0.25, (
        "Expected measured blade travel and obstacle clearance"
    )
    return {
        "pose_samples": len(samples),
        "minimum_obstacle_clearance_m": min_clearance if math.isfinite(min_clearance) else None,
        "minimum_swept_chassis_to_drivable_edge_m": min_body_edge,
        "minimum_spinning_deck_to_lawn_edge_m": min_deck_edge,
        "measured_blade_travel_m": active_distance,
    }


def verify_outlines(samples, field):
    """Check measured spinning-blade travel around both fixture rings."""
    cutting = MultiPoint([(x, y) for x, y, _, spinning in samples if spinning])
    assert not cutting.is_empty
    clearances = {}
    for area in field["areas"]:
        if area["properties"]["type"] not in ("mow", "obstacle"):
            continue
        ring = [(p["x"], p["y"]) for p in area["outline"]]
        # Side midpoints exercise every side of the lawn and the flower bed.
        distances = [Point((x + xx) / 2, (y + yy) / 2).distance(cutting)
                     for (x, y), (xx, yy) in zip(ring, ring[1:] + ring[:1])]
        clearances[area["id"]] = max(distances)
        assert max(distances) < 0.68, f"Blade missed the {area['id']} outline: {distances}"
    return {"max_outline_midpoint_distance_m": clearances}
