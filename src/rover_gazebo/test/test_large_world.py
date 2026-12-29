"""The large warehouse, and proof that adding it left the default one alone."""

import hashlib
import itertools
import json
import math
import xml.etree.ElementTree as ElementTree
from collections import Counter, deque
from pathlib import Path

import cv2
import pytest
import yaml

from rover_gazebo import cameras, scenery, vehicles, world_gen
from rover_gazebo import layout as layout_lib

SHARE = Path(__file__).parents[1]
CURRENT = layout_lib.load(layout_lib.find("warehouse", SHARE))
LARGE = layout_lib.load(layout_lib.find("warehouse_large", SHARE))
ROBOT_RADIUS = 0.5  # the planner's, see nav2.yaml
PLANNING_WINDOW = 25.0  # half the width of Nav2's global costmap, which moves with the robot
MAX_TRIANGLES = 1_200_000

# SHA-256 of the default world, all film cameras included, so that work on the large one can not
# change it by accident. The values are those of the detailed look with walking people, before the
# large warehouse was merged into it, plus its two charging plates and its stock labels. When you
# change the default world on purpose, put the new values here: the failing test prints them.
DEFAULT_WORLD = {
    "low": "610a6b483d3cba8b665f8d1672acb5df1a0c644cbf9b24f6cfe076e1cbf6c272",
    "high": "5ecd11e61bd54ce5aa9f5dee38362ee40d3e7d2868f5868e38d87ee312726603",
}


@pytest.mark.parametrize("quality", ["low", "high"])
def test_the_default_world_is_unchanged(tmp_path, quality):
    film = cameras.names(cameras.load(SHARE / "config/film.yaml"))
    world = world_gen.generate(CURRENT, tmp_path, quality=quality, cameras_wanted=film)
    text = world.read_text().replace(str(tmp_path.resolve()), "OUT")
    text = text.replace(str(SHARE.resolve()), "SHARE")
    assert hashlib.sha256(text.encode()).hexdigest() == DEFAULT_WORLD[quality]


def test_layouts_are_found_by_name_and_by_path(tmp_path):
    path = layout_lib.find("warehouse_large", SHARE)
    assert layout_lib.find(str(path), tmp_path) == path
    with pytest.raises(ValueError, match="no warehouse layout 'warehouse_huge'"):
        layout_lib.find("warehouse_huge", SHARE)


def test_it_is_two_to_three_times_as_large():
    ratio = math.prod(LARGE["size"]) / math.prod(CURRENT["size"])
    assert 2 <= ratio <= 3


def movers(layout):
    return layout["people"] + layout.get("vehicles", [])


def boxes():
    signs = [
        layout_lib.Box(f"sign_{s['id']}", *s["pose"], 0.02, world_gen.PLATE_WIDTH, 0.76)
        for s in LARGE["signs"]
    ]
    return layout_lib.all_boxes(LARGE) + signs


def points(route, spacing=0.1):
    result = []
    for (x0, y0), (x1, y1) in zip(route, route[1:], strict=False):
        n = math.ceil(math.hypot(x1 - x0, y1 - y0) / spacing)
        result += [(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n) for i in range(n + 1)]
    return result


@pytest.mark.parametrize("quality", world_gen.QUALITIES)
def test_world_is_complete_and_every_mesh_exists(tmp_path, quality):
    film = tuple(LARGE["film_cameras"])
    root = ElementTree.parse(
        world_gen.generate(LARGE, tmp_path, quality=quality, cameras_wanted=film)
    ).getroot()
    names = [model.get("name") for model in root.iter("model")]
    assert max(Counter(names).values()) == 1
    wanted = {f"sign_{s['id']}" for s in LARGE["signs"]} | {m["name"] for m in movers(LARGE)}
    assert wanted <= set(names)
    for uri in root.iter("uri"):
        assert Path(uri.text.removeprefix("file://")).is_file(), uri.text


def test_high_quality_stays_within_its_triangle_budget(tmp_path):
    root = ElementTree.parse(world_gen.generate(LARGE, tmp_path, quality="high")).getroot()
    count = {}
    total = 0
    for uri in root.iter("uri"):
        if not uri.text.endswith(".gltf"):
            continue
        if uri.text not in count:
            gltf = json.loads(Path(uri.text.removeprefix("file://")).read_text())
            count[uri.text] = sum(
                gltf["accessors"][p["indices"]]["count"] // 3
                for mesh in gltf["meshes"]
                for p in mesh["primitives"]
            )
        total += count[uri.text]
    print(f"{total} triangles")
    assert total < MAX_TRIANGLES


def test_every_inner_wall_can_be_seen_in_high_quality():
    placed = json.loads((SHARE / "config" / LARGE["placements"]).read_text())
    seen = {tuple(i["xyz"][:2]) for i in placed["instances"] if i["group"] == "layout"}
    for wall in LARGE["walls"]:
        assert tuple(wall["pose"][:2]) in seen, f"{wall['name']}: run placements_large.py"


def test_the_range_sensors_measure_the_same_in_both_qualities(tmp_path):
    def solids(quality):
        root = ElementTree.parse(
            world_gen.generate(LARGE, tmp_path / quality, quality=quality)
        ).getroot()
        return {
            model.get("name"): (
                model.findtext("pose"),
                [ElementTree.tostring(c).strip() for c in model.iter("collision")],
            )
            for model in root.iter("model")
            if model.find(".//collision") is not None  # the rest only cameras see
        }

    assert solids("low") == solids("high")


def test_the_open_dock_is_closed_for_the_robot():
    """The truck outside is only scenery. The hall must end at a gate and an unbroken wall."""
    data = json.loads((SHARE / "config" / LARGE["placements"]).read_text())["instances"]
    (door,) = [i for i in data if i["model"] == "dock_door_open"]
    (truck,) = [i for i in data if i["model"] == "box_truck"]
    x, y, _ = door["xyz"]
    assert truck["xyz"][0] > x + 0.2 and truck["xyz"][1:] == [y, 0.0]
    (gate,) = [b for b in layout_lib.boxes(LARGE, "props") if b.name == "dock_gate"]
    (wall,) = [b for b in layout_lib.all_boxes(LARGE) if b.name == "wall_east"]
    for v in (i / 20 for i in range(-30, 31)):
        assert gate.distance(gate.x, y + v) == 0, "the lidar and the depth camera look through"
        assert wall.distance(x + 0.1, y + v) == 0
    assert gate.size_z > 1.0 and wall.size_z == LARGE["wall_height"]
    assert 0 < x - gate.x < 2 * ROBOT_RADIUS, "no room behind the gate"


def test_low_obstacles_are_below_the_lidar_and_everything_else_is_not():
    for group in ("walls", "racks", "props"):
        assert all(box.size_z > 0.3 for box in layout_lib.boxes(LARGE, group))
    assert all(box.size_z < 0.22 for box in layout_lib.boxes(LARGE, "low_obstacles"))


def tagged(layout):
    return [(t["id"], t["name"]) for group in ("signs", "stations", "items") for t in layout[group]]


def yaml_file(name):
    return yaml.safe_load((SHARE.parent / name).read_text())


def test_one_tag_means_one_thing_in_every_warehouse():
    """Signs, the arm's table and its boxes share one set of ids, over all layouts."""
    meaning = {}
    for path in (SHARE / "config").glob("warehouse*.yaml"):
        tags = tagged(layout_lib.load(path))
        assert len({i for i, _ in tags}) == len({name for _, name in tags}) == len(tags), path.name
        for tag, name in tags:
            assert meaning.setdefault(tag, name) == name, (path.name, tag)
    assert len(set(meaning.values())) == len(meaning)


def test_the_robot_knows_what_the_tags_mean():
    places = yaml_file("rover_places/config/places.yaml")["places"]["ros__parameters"]
    arm = yaml_file("rover_arm/config/arm.yaml")["arm"]["ros__parameters"]
    ids, items = places["tags.ids"], arm["items.ids"]
    assert not set(ids) & set(items) and arm["table_tag"] in ids
    known = dict(zip(ids + items, places["tags.names"] + arm["items.names"], strict=True))
    known = {tag: name.lower() for tag, name in known.items()}
    for layout in (CURRENT, LARGE):
        assert set(tagged(layout)) <= set(known.items())


def standing_points(sign):
    x, y, yaw = sign["pose"]
    return [(x + s * 0.8 * math.cos(yaw), y + s * 0.8 * math.sin(yaw)) for s in (1, -1)]


def test_every_place_is_within_the_planning_window_of_every_spot():
    """Nav2 refuses a goal outside its window. "Go to area A" must work from any corner."""
    places = [p for sign in LARGE["signs"] + LARGE["stations"] for p in standing_points(sign)]
    places.append((LARGE["start"]["x"], LARGE["start"]["y"]))
    for axis, size in enumerate(LARGE["size"]):
        for place in places:
            assert size / 2 - ROBOT_RADIUS + abs(place[axis]) < PLANNING_WINDOW, place


def test_signs_can_be_seen_from_both_sides():
    for sign in LARGE["signs"]:
        x, y, yaw = sign["pose"]
        for d in (i / 10 for i in range(-20, 21)):
            point = (x + d * math.cos(yaw), y + d * math.sin(yaw))
            for box in layout_lib.boxes(LARGE, "props") + layout_lib.boxes(LARGE, "low_obstacles"):
                if not box.name.startswith("post_"):  # what carries the sign
                    assert box.distance(*point) > 0.3, (sign["label"], box.name)


def test_routes_are_clear_of_obstacles_and_of_each_other():
    for person in LARGE["people"]:
        for point in points(person["route"]):
            assert min(box.distance(*point) for box in boxes()) > 0.5, person["name"]
    for vehicle in LARGE["vehicles"]:
        turning = math.hypot(*vehicle["size"][:2]) / 2
        for point in points(vehicle["route"]):
            # Room for it to turn on the spot at the ends of its route.
            assert min(box.distance(*point) for box in boxes()) > turning, vehicle["name"]
    routes = {m["name"]: points(m["route"]) for m in movers(LARGE)}
    for a in routes:
        for b in routes:
            if a < b:
                assert min(math.dist(p, q) for p in routes[a] for q in routes[b]) > 1.4, (a, b)


def test_the_robot_can_drive_to_both_sides_of_every_sign():
    """Flood fill from the start over the floor where the planner's disc fits."""
    step = 0.1
    solid = boxes()
    half = [size / 2 for size in LARGE["size"]]
    start = (round(LARGE["start"]["x"] / step), round(LARGE["start"]["y"] / step))
    seen, queue = {start}, deque([start])
    while queue:
        i, j = queue.popleft()
        for cell in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)):
            x, y = cell[0] * step, cell[1] * step
            if cell in seen or abs(x) > half[0] or abs(y) > half[1]:
                continue
            if all(b.distance(x, y) > ROBOT_RADIUS for b in solid):
                seen.add(cell)
                queue.append(cell)
    for sign in LARGE["signs"]:
        for x, y in standing_points(sign):
            near = min(math.hypot(i * step - x, j * step - y) for i, j in seen)
            assert near < 0.45, (sign["label"], round(near, 2))
    area = len(seen) * step**2
    assert area > 500


def test_no_rack_can_be_mistaken_for_its_neighbour():
    """Identical racks at one spacing once made SLAM close loops in the wrong aisle.

    Loop closure searches 1.25 m around the estimate. Moving the whole floor plan by up to an aisle
    must therefore never put one rack where another one stands.
    """
    racks = [b for b in layout_lib.boxes(LARGE, "racks") if b.name.startswith("rack_")]
    shifts = Counter()
    for a in racks:
        for b in racks:
            if a is not b and (a.size_x, a.size_y, a.yaw) == (b.size_x, b.size_y, b.yaw):
                shifts[(round((b.x - a.x) / 0.4), round((b.y - a.y) / 0.4))] += 1
    assert max(shifts.values()) == 1


def test_a_vehicle_keeps_its_distance():
    (vehicle,) = LARGE["vehicles"]
    length, width, _ = vehicle["size"]
    assert vehicles.courtesy_distance(vehicle) > math.hypot(length, width) / 2 + 0.5
    box = vehicles.box(vehicle, 1.0, 2.0, math.pi / 2)
    assert box.distance(1.0, 2.0 + length / 2 + 0.5) == pytest.approx(0.5)


def test_collision_boxes_and_meshes_have_the_same_outline():
    """What the depth camera sees of a mesh must not stick out of the box the lidar measures."""
    for prop in LARGE["props"]:
        gltf = json.loads((SHARE / f"models/meshes/{prop['model']}.gltf").read_text())
        accessors = [
            gltf["accessors"][p["attributes"]["POSITION"]]
            for mesh in gltf["meshes"]
            for p in mesh["primitives"]
        ]
        offset = (prop.get("offset", 0.0), 0.0)
        for axis in (0, 1):
            low = min(a["min"][axis] for a in accessors) - offset[axis]
            high = max(a["max"][axis] for a in accessors) - offset[axis]
            half = prop["size"][axis] / 2
            assert -half - 0.06 < low and high < half + 0.06, (prop["name"], axis, low, high)


def test_the_floor_and_its_baked_light_are_those_of_this_hall():
    """After a change of the layout: placements_large, build_world_large and floor_light_large."""
    for mesh in scenery.FLOOR_MESHES:
        name = mesh.removeprefix("floor")
        gltf = json.loads((SHARE / f"models/meshes/{LARGE['floor']}{name}.gltf").read_text())
        for mesh in gltf["meshes"]:
            for part in mesh["primitives"]:
                assert "TEXCOORD_1" in part["attributes"]
                box = gltf["accessors"][part["attributes"]["POSITION"]]
                assert "marking" in name or box["min"][2] == box["max"][2] == 0.0
                for axis, size in enumerate(LARGE["size"]):
                    assert box["max"][axis] <= size / 2 + 0.21
                    assert name or box["max"][axis] == pytest.approx(size / 2 + 0.2)
    light = SHARE / f"models/textures/{LARGE['floor']}_light.jpg"
    height, width = cv2.imread(str(light)).shape[:2]
    assert width / height == pytest.approx(32.4 / 28.4, abs=0.01)


def test_bays_are_on_the_open_floor_and_painted():
    data = json.loads((SHARE / "config" / LARGE["placements"]).read_text())
    corners = {tuple(i[1:3]) for i in data["inlays"]}
    for x0, y0, x1, y1 in LARGE["bays"]:
        assert (x0, y0) in corners, "run placements_large.py and build_world_large.py"
        for corner in itertools.product((x0, x1), (y0, y1)):
            assert min(box.distance(*corner) for box in boxes()) > 0.0, corner


def test_no_film_camera_stands_in_a_route():
    for name, camera in LARGE["film_cameras"].items():
        for mover in movers(LARGE):
            near = min(math.dist(camera["position"][:2], p) for p in points(mover["route"]))
            assert near > 0.8, (name, mover["name"])


def test_letters_hang_at_every_area_above_the_view_of_the_robot():
    data = json.loads((SHARE / "config" / LARGE["placements"]).read_text())["instances"]
    letters = [i for i in data if "_letter_" in i["model"]]
    signs = {s["label"].lower() for s in LARGE["signs"]} - {"chg"}
    assert sorted(i["model"][-1] for i in letters) == sorted(signs)
    for item in letters:
        gltf = json.loads((SHARE / f"models/meshes/{item['model']}.gltf").read_text())
        accessors = [p["attributes"]["POSITION"] for m in gltf["meshes"] for p in m["primitives"]]
        assert min(gltf["accessors"][a]["min"][2] for a in accessors) > 2.4


def test_nobody_walks_past_the_charging_plates():
    for charger in LARGE["chargers"]:
        for mover in movers(LARGE):
            assert min(math.dist(charger["pose"][:2], p) for p in points(mover["route"])) > 1.5
