from itertools import batched
import json
from pathlib import Path
from xml.etree import ElementTree as ET

from shapely.geometry import Polygon, box
from shapely.ops import unary_union

from openmower_bringup.gazebo_yard import prepare_gazebo_yard


def outline(xmin, ymin, xmax, ymax):
    return [{"x": x, "y": y} for x, y in box(xmin, ymin, xmax, ymax).exterior.coords[:-1]]


def top_of_mesh(path):
    vertices = [tuple(map(float, line.split()[1:])) for line in path.read_text().splitlines()
                if line.lstrip().startswith("vertex ")]
    height = max(point[2] for point in vertices)
    return unary_union([Polygon([point[:2] for point in triangle]) for triangle in batched(vertices, 3)
                        if all(point[2] == height for point in triangle)])


def test_world_shows_mowing_access_and_obstacle_topology(tmp_path):
    map_path = tmp_path / "map.json"
    map_path.write_text(json.dumps({
        "areas": [
            {"id": "lawn", "properties": {"type": "mow"}, "outline": outline(0, 0, 10, 10)},
            {"id": "no-cut", "properties": {"type": "mow", "mowable": False}, "outline": outline(10, 0, 15, 10)},
            {"id": "bed", "properties": {"type": "obstacle"}, "outline": outline(2, 2, 8, 8),
             "holes": [outline(4, 4, 6, 6)]},
        ],
        "docking_stations": [],
    }))
    template = Path(__file__).resolve().parents[2] / "openmower_simulation/worlds/mower_yard.sdf"
    world_path, _ = prepare_gazebo_yard(map_path, template, tmp_path / "run")
    world = ET.parse(world_path).getroot().find("world")
    bed, hole = box(2, 2, 8, 8), box(4, 4, 6, 6)
    expected = {
        "mowing_areas": box(0, 0, 10, 10).difference(bed),
        "access_areas": box(10, 0, 15, 10).union(hole),
        "map_obstacles": bed.difference(hole),
    }
    for model, shape in expected.items():
        link = world.find(f"model[@name='{model}']/link")
        mesh = link.findtext("visual/geometry/mesh/uri")
        assert top_of_mesh(Path(mesh)).equals(shape), model
        assert link.findtext("collision/geometry/mesh/uri") == (mesh if model == "map_obstacles" else None)
