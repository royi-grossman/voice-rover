"""The meshes of the high world must look good without the range sensors noticing them."""

import json
import math
import struct
import xml.etree.ElementTree as ElementTree
from collections import Counter
from pathlib import Path

import pytest

from rover_gazebo import gait, scenery, world_gen
from rover_gazebo import layout as layout_lib

PACKAGE = Path(__file__).parents[1]
LAYOUT = layout_lib.load(PACKAGE / "config" / "warehouse.yaml")
PLACEMENTS = json.loads((PACKAGE / "config" / "placements.json").read_text())
MESHES = PACKAGE / "models" / "meshes"
RACK_HEIGHT = 1.8
OUT_OF_SIGHT = 2.4  # metres; the depth camera sees up to here at the end of its range


def gltf(name):
    return json.loads((MESHES / f"{name}.gltf").read_text())


def bounds(name):
    """Lowest and highest corner of a mesh, from the glTF header."""
    data = gltf(name)
    boxes = [
        data["accessors"][part["attributes"]["POSITION"]]
        for mesh in data["meshes"]
        for part in mesh["primitives"]
    ]
    low = [min(b["min"][i] for b in boxes) for i in range(3)]
    return low, [max(b["max"][i] for b in boxes) for i in range(3)]


def triangles(name):
    data = gltf(name)
    return sum(
        data["accessors"][part["indices"]]["count"] // 3
        for mesh in data["meshes"]
        for part in mesh["primitives"]
    )


@pytest.fixture(scope="module")
def world(tmp_path_factory):
    path = world_gen.generate(LAYOUT, tmp_path_factory.mktemp("world"), quality="high")
    return ElementTree.parse(path).getroot()


def test_the_scene_stays_within_its_triangle_budget(world):
    used = Counter(
        Path(uri.text).stem for uri in world.iter("uri") if uri.text and uri.text.endswith(".gltf")
    )
    assert sum(triangles(name) * count for name, count in used.items()) <= 600_000


def test_every_picture_of_the_high_world_exists(world):
    kinds = ("albedo_map", "normal_map", "roughness_map", "light_map")
    pictures = {e.text for kind in kinds for e in world.iter(kind)}
    assert any(p.endswith("floor_light.jpg") for p in pictures)
    for picture in pictures:
        assert Path(picture.removeprefix("file://")).is_file(), picture
    for name in {Path(uri.text).stem for uri in world.iter("uri") if uri.text.endswith(".gltf")}:
        for image in gltf(name).get("images", []):
            assert (MESHES / image["uri"]).is_file(), (name, image["uri"])


def test_rack_loads_stay_inside_the_shape_the_sensors_measure():
    racks = [r for r in LAYOUT["racks"] if r["name"].startswith("rack_")]
    loads = [i for i in PLACEMENTS["instances"] if i["model"].startswith("load_")]
    assert len({i["model"] for i in loads}) >= 6, "the racks should not all hold the same"
    for item in loads:
        x, y, z = item["xyz"]
        low, high = bounds(item["model"])
        inside = [
            r
            for r in racks
            if all(
                abs(c - centre) + max(abs(low[k]), abs(high[k])) <= size / 2 + 0.001
                for k, (c, centre, size) in enumerate(
                    zip((x, y), r["pose"][:2], r["size"][:2], strict=True)
                )
            )
        ]
        assert inside, item
        assert low[2] > -0.001 and z + high[2] <= RACK_HEIGHT, item


def test_paint_on_the_floor_is_flat():
    for name in ("floor_marking_white", "floor_marking_yellow"):
        low, high = bounds(name)
        assert 0 < low[2] and high[2] < 0.0035


def corners(name):
    """The corner points of every triangle of a mesh."""
    data = gltf(name)
    raw = (MESHES / data["buffers"][0]["uri"]).read_bytes()

    def read(index, code, width):
        accessor = data["accessors"][index]
        view = data["bufferViews"][accessor["bufferView"]]
        start = view.get("byteOffset", 0) + accessor.get("byteOffset", 0)
        values = struct.unpack_from(f"<{accessor['count'] * width}{code}", raw, start)
        return [values[i : i + width] for i in range(0, len(values), width)]

    for mesh in data["meshes"]:
        for part in mesh["primitives"]:
            kind = {5123: "H", 5125: "I"}[data["accessors"][part["indices"]]["componentType"]]
            points = read(part["attributes"]["POSITION"], "f", 3)
            order = [i for (i,) in read(part["indices"], kind, 1)]
            for k in range(0, len(order), 3):
                yield [points[i] for i in order[k : k + 3]]


def test_the_coloured_floor_is_one_plane_without_holes_or_overlaps():
    area = 0.0
    for name in ("floor", "floor_coat_green", "floor_coat_blue", "floor_coat_white"):
        low, high = bounds(name)
        assert low[2] == high[2] == 0.0, "coloured concrete must not be higher than plain"
        for a, b, c in corners(name):
            area += ((b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1])) / 2
    width, depth = (v + 0.4 for v in LAYOUT["size"])
    assert math.isclose(area, width * depth, rel_tol=1e-4)


def test_boards_are_part_of_the_wall_and_do_not_stand_out():
    for board in ("packing", "notice", "safety"):
        assert bounds(f"wall_panel_{board}") == bounds("wall_panel")
        front = [t for t in corners(f"wall_panel_{board}") if all(p[0] > 0.0001 for p in t)]
        plain = [t for t in corners("wall_panel") if all(p[0] > 0.0001 for p in t)]
        assert len(front) == len(plain)


def test_wall_letters_are_flush_and_above_the_view_of_the_depth_camera():
    for letter in "abcd":
        low, high = bounds(f"wall_letter_{letter}")
        assert high[0] < 0.0  # x = 0 is the wall
        assert low[2] > OUT_OF_SIGHT


def test_the_floor_and_its_baked_light_fit_the_layout():
    """After a change of the layout: placements.py, build_world.py and bake_floor.py again."""
    low, high = bounds("floor")
    for axis in (0, 1):
        assert math.isclose(high[axis] - low[axis], LAYOUT["size"][axis] + 0.4, abs_tol=0.01)
    for name in scenery.FLOOR_MESHES:
        for mesh in gltf(name)["meshes"]:
            assert all("TEXCOORD_1" in part["attributes"] for part in mesh["primitives"])


def test_a_walking_person_is_the_same_body_for_sensors_and_physics(tmp_path):
    """The figure of the high world is only looks: no collisions, nothing the lidar sees."""
    layout = {**LAYOUT, "people": [*LAYOUT["people"], {"name": "third", "speed": 0.5, "vest":
              "orange", "route": [[0, 0], [1, 0]]}]}  # fmt: skip
    roots = {
        quality: ElementTree.parse(
            world_gen.generate(layout, tmp_path / quality, quality=quality)
        ).getroot()
        for quality in ("low", "high")
    }

    def body(root, name):
        model = root.find(f".//model[@name='{name}']")
        shapes = [
            (v.get("name"), v.findtext("pose"), ElementTree.tostring(v.find("geometry")))
            for v in model.iter("visual")
        ]
        rest = [ElementTree.tostring(e).strip() for t in ("inertial", "collision", "plugin")
                for e in model.iter(t)]  # fmt: skip
        return model.findtext("pose"), shapes, rest

    for person in layout["people"]:
        name = person["name"]
        assert body(roots["low"], name) == body(roots["high"], name)
        assert roots["low"].find(f".//model[@name='{name}_torso']") is None
        for part in gait.PARTS:
            model = roots["high"].find(f".//model[@name='{name}_{part}']")
            assert model.findtext("static") == "true" and model.find(".//collision") is None
            assert int(model.findtext(".//visibility_flags")) & scenery.LIDAR_MASK == 0
            assert Path(model.findtext(".//uri").removeprefix("file://")).exists()
