"""Build a Gazebo yard in the saved map's metre and radian coordinate system."""

from hashlib import sha256
import math
from xml.etree import ElementTree as ET

from shapely import constrained_delaunay_triangles, get_parts, orient_polygons
from shapely.geometry import GeometryCollection, Point
from shapely.ops import unary_union

from openmower_coverage.geometry import is_mowing_area, obstacle_cut_exclusions
from openmower_map.geometry import active_shapes
from openmower_map.storage import EMPTY_MAP, MapStore, revision_of, selected_dock

from .configuration import atomic_write


def _set_text(element, tag, value):
    """Set a child element's text, creating a missing tag in the SDF template."""
    child = element.find(tag)
    if child is None:
        child = ET.SubElement(element, tag)
    child.text = value


def _coordinates(*values):
    """Format an SDF pose or STL vector as space-separated components."""
    return " ".join(str(value) for value in values)


def _facets(shape, height, solid):
    """Yield triangle normals and vertices, adding walls and a base for solid obstacles."""
    # Constrained triangulation (GEOS 3.10+) keeps every area boundary and hole.
    triangles = orient_polygons(constrained_delaunay_triangles(shape))
    for triangle in triangles.geoms:
        top = tuple((*xy, height) for xy in triangle.exterior.coords[:3])
        yield (0, 0, 1), top
        if solid:
            yield (0, 0, -1), tuple((*point[:2], 0) for point in reversed(top))
    if solid:
        for polygon in get_parts(orient_polygons(shape)):
            for ring in (polygon.exterior, *polygon.interiors):
                for start, end in zip(ring.coords, ring.coords[1:]):
                    dx, dy = end[0] - start[0], end[1] - start[1]
                    length = math.hypot(dx, dy)
                    if not length:
                        continue
                    normal = (dy / length, -dx / length, 0)
                    yield normal, ((*start, 0), (*end, 0), (*end, height))
                    yield normal, ((*start, 0), (*end, height), (*start, height))


def _add_mesh(world, directory, name, shape, color, height, *, solid=False):
    """Write a static STL model and enable collisions only for solid geometry."""
    if shape.is_empty:
        return
    lines = [f"solid {name}"]
    for normal, vertices in _facets(shape, height, solid):
        lines.extend([f"  facet normal {_coordinates(*normal)}", "    outer loop"])
        lines.extend(f"      vertex {_coordinates(*point)}" for point in vertices)
        lines.extend(["    endloop", "  endfacet"])
    lines.extend([f"endsolid {name}", ""])
    path = directory / f"{name}.stl"
    atomic_write(path, "\n".join(lines).encode())

    model = ET.SubElement(world, "model", name=name)
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", name="geometry")
    visual = ET.SubElement(link, "visual", name="outline")
    mesh = ET.SubElement(ET.SubElement(visual, "geometry"), "mesh")
    ET.SubElement(mesh, "uri").text = str(path)
    material = ET.SubElement(visual, "material")
    for property_name in ("ambient", "diffuse"):
        ET.SubElement(material, property_name).text = color
    if solid:
        collision = ET.SubElement(link, "collision", name="outline")
        mesh = ET.SubElement(ET.SubElement(collision, "geometry"), "mesh")
        ET.SubElement(mesh, "uri").text = str(path)


def _place_dock(world, dock, simulation):
    """Align the charging plate with the mapped dock or remove it and return the fallback pose."""
    model = world.find("model[@name='dock']")
    if dock is None:
        world.remove(model)
        x, y, yaw = (float(simulation.get(key, 0.0)) for key in ("dock_x", "dock_y", "dock_yaw"))
    else:
        x, y, yaw = float(dock["position"]["x"]), float(dock["position"]["y"]), float(dock["heading"])
        # The shared template sets the charging plate relative to a mower at the origin.
        dx, dy, z, roll, pitch, plate_yaw = map(float, model.findtext("pose").split())
        cosine, sine = math.cos(yaw), math.sin(yaw)
        _set_text(model, "pose", _coordinates(x + dx * cosine - dy * sine, y + dx * sine + dy * cosine,
                                              z, roll, pitch, yaw + plate_yaw))
    return {"dock_x": x, "dock_y": y, "dock_yaw": yaw}


def _configure_camera(world, x, y):
    """Aim the Gazebo view at the mower's starting coordinates."""
    gui = ET.SubElement(world, "gui")
    view = ET.SubElement(gui, "plugin", filename="MinimalScene", name="3D View")
    layout = ET.SubElement(view, "gz-gui")
    ET.SubElement(layout, "title").text = "3D View"
    ET.SubElement(layout, "property", type="bool", key="showTitleBar").text = "false"
    ET.SubElement(layout, "property", type="string", key="state").text = "docked"
    ET.SubElement(view, "engine").text = "ogre2"
    ET.SubElement(view, "scene").text = "scene"
    ET.SubElement(view, "ambient_light").text = "0.55 0.55 0.55"
    ET.SubElement(view, "background_color").text = "0.78 0.82 0.86"
    offset, height = 3, 4
    pitch = math.atan2(height, math.hypot(offset, offset))
    ET.SubElement(view, "camera_pose").text = _coordinates(x + offset, y - offset, height, 0, pitch, 3 * math.pi / 4)


def prepare_gazebo_yard(map_path, template, run_dir, simulation=None):
    """Return the generated world path and its dock pose."""
    if map_path.exists():
        document, revision = MapStore(map_path).read()
    else:
        document, revision = EMPTY_MAP, revision_of(EMPTY_MAP)
    xml = template.read_bytes()
    sdf = ET.fromstring(xml)
    world = sdf.find("world")
    simulation = simulation or {}
    dock = _place_dock(world, selected_dock(document), simulation)
    dock_x, dock_y = dock["dock_x"], dock["dock_y"]
    initial_pose = simulation.get("initial_pose")
    x, y, yaw = (dock_x, dock_y, dock["dock_yaw"]) if initial_pose is None else initial_pose
    _set_text(world.find("model[@name='mower']"), "pose", _coordinates(x, y, 0, 0, 0, yaw))
    revision = sha256(xml + revision.encode() + repr(dock).encode())
    if initial_pose is not None:
        revision.update(repr((x, y, yaw)).encode())
    directory = run_dir.resolve() / f"gazebo-yard-{revision.hexdigest()[:12]}"

    world.remove(world.find("model[@name='flower_bed']"))
    # Match the map server's treatment of inactive features and polygon holes.
    driving, obstacles = active_shapes(document, [])
    mowing, _ = active_shapes({"areas": [area for area in document["areas"] if is_mowing_area(area)]}, [])
    occupied = unary_union(obstacles)
    lawn = unary_union(mowing).difference(unary_union(obstacle_cut_exclusions(obstacles)))
    access = unary_union(driving).difference(unary_union([occupied, lawn]))
    _add_mesh(world, directory, "mowing_areas", lawn, "0.29 0.57 0.22 1", 0.006)
    _add_mesh(world, directory, "access_areas", access, "0.61 0.54 0.39 1", 0.006)
    _add_mesh(world, directory, "map_obstacles", occupied, "0.45 0.25 0.15 1", 0.25, solid=True)

    xmin, ymin, xmax, ymax = GeometryCollection([lawn, access, occupied, Point(dock_x, dock_y), Point(x, y)]).bounds
    ground = world.find("model[@name='ground']")
    _set_text(ground, "pose", _coordinates((xmin + xmax) / 2, (ymin + ymax) / 2, 0, 0, 0, 0))
    for size in ground.findall("link/*/geometry/plane/size"):
        size.text = _coordinates(xmax - xmin + 10, ymax - ymin + 10)
    grass = ground.find("link/visual/material")
    _set_text(grass, "diffuse", "0.26 0.31 0.24 1")
    _configure_camera(world, x, y)

    path = directory / template.name
    ET.indent(sdf)
    atomic_write(path, ET.tostring(sdf, encoding="utf-8", xml_declaration=True))
    return path, dock
