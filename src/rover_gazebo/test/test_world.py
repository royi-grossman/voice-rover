import itertools
import math
import xml.etree.ElementTree as ElementTree
from pathlib import Path

import pytest

from rover_gazebo import cameras, scenery, world_gen
from rover_gazebo import layout as layout_lib

LAYOUT = layout_lib.load(Path(__file__).parents[1] / "config" / "warehouse.yaml")
LARGE = layout_lib.load(Path(__file__).parents[1] / "config" / "warehouse_large.yaml")
HALLS = [pytest.param(LAYOUT, id="default"), pytest.param(LARGE, id="large")]


def test_world_is_well_formed_and_complete(tmp_path):
    root = ElementTree.parse(world_gen.generate(LAYOUT, tmp_path)).getroot()
    names = {model.get("name") for model in root.iter("model")}
    assert {f"sign_{i}" for i in range(5)} <= names
    assert {person["name"] for person in LAYOUT["people"]} <= names


def test_low_obstacles_are_below_the_lidar():
    assert all(box.size_z < 0.22 for box in layout_lib.boxes(LAYOUT, "low_obstacles"))


def test_people_routes_are_clear_of_obstacles():
    for person in LAYOUT["people"]:
        (x0, y0), (x1, y1) = person["route"]
        for i in range(101):
            x, y = x0 + (x1 - x0) * i / 100, y0 + (y1 - y0) * i / 100
            assert min(box.distance(x, y) for box in layout_lib.all_boxes(LAYOUT)) > 0.3


def visuals(world):
    return ElementTree.parse(world).getroot().iter("visual")


def test_low_quality_draws_no_meshes_of_the_scenery(tmp_path):
    world = world_gen.generate(LAYOUT, tmp_path)
    assert not [v for v in visuals(world) if v.find("visibility_flags") is not None]
    assert ".gltf" not in world.read_text()


def test_high_quality_keeps_the_shapes_the_range_sensors_measure(tmp_path):
    def shapes(world, proxies_only):
        root = ElementTree.parse(world).getroot()
        result = {}
        for model in root.iter("model"):
            collisions = [ElementTree.tostring(c).strip() for c in model.iter("collision")]
            drawn = [
                ElementTree.tostring(v.find("geometry")).strip()
                for v in model.iter("visual")
                if not proxies_only
                or v.findtext("visibility_flags", str(scenery.EVERYTHING))
                not in (str(scenery.MESH), str(scenery.CEILING), str(scenery.FRONT_WALL))
            ]
            # A model that is neither drawn for the lidar nor solid is only looks.
            if model.get("name") not in ("floor", "scenery") and (collisions or drawn):
                result[model.get("name")] = (model.findtext("pose"), collisions, drawn)
        return result

    low = shapes(world_gen.generate(LAYOUT, tmp_path / "low"), False)
    high = shapes(world_gen.generate(LAYOUT, tmp_path / "high", quality="high"), True)
    # Signs and stock labels carry their tag in both, so they compare like everything else.
    assert high.keys() == low.keys()
    for name, (pose, collisions, drawn) in low.items():
        assert high[name][0] == pose, name
        assert high[name][1] == collisions, name
        if not name.startswith(("sign_", "label_")):
            assert high[name][2] == drawn, name


def test_every_mesh_of_the_high_world_exists(tmp_path):
    world = world_gen.generate(LAYOUT, tmp_path, quality="high")
    for uri in ElementTree.parse(world).getroot().iter("uri"):
        assert Path(uri.text.removeprefix("file://")).is_file(), uri.text


def test_lidar_mask_matches_the_robot_description():
    sensors = Path(__file__).parents[2] / "rover_description/urdf/sensors.xacro"
    assert f"<visibility_mask>{scenery.LIDAR_MASK}</visibility_mask>" in sensors.read_text()


def test_props_stay_off_the_signs_viewpoints():
    for sign in LAYOUT["signs"]:
        x, y, yaw = sign["pose"]
        for side in (1, -1):
            for i in range(21):
                d = side * i / 10
                point = (x + d * math.cos(yaw), y + d * math.sin(yaw))
                for box in layout_lib.boxes(LAYOUT, "props"):
                    assert box.distance(*point) > 0.3, (sign["label"], box.name)


def test_the_live_chase_view_is_light_and_no_film_camera(tmp_path):
    film = cameras.load(Path(__file__).parents[1] / "config" / "film.yaml")
    assert cameras.LIVE not in cameras.names(film)
    world = world_gen.generate(LAYOUT, tmp_path, cameras_wanted=(cameras.LIVE,))
    (sensor,) = ElementTree.parse(world).getroot().iter("sensor")
    assert sensor.findtext("topic") == "film/chase_view"
    assert float(sensor.findtext("update_rate")) <= 10
    assert int(sensor.findtext("camera/image/width")) <= 960


def test_a_world_without_cameras_wanted_has_none(tmp_path):
    root = ElementTree.parse(world_gen.generate(LAYOUT, tmp_path, quality="high")).getroot()
    assert not list(root.iter("sensor"))


def test_nobody_walks_into_a_fixed_film_camera():
    film = cameras.load(Path(__file__).parents[1] / "config" / "film.yaml")
    for name, camera in film["cameras"].items():
        if "position" not in camera:
            continue
        x, y = camera["position"][:2]
        for person in LAYOUT["people"]:
            for a, b in itertools.pairwise(person["route"]):
                along = [a[k] + (b[k] - a[k]) * i / 100 for i in range(101) for k in (0, 1)]
                near = min(math.dist((x, y), p) for p in zip(along[::2], along[1::2], strict=True))
                assert near > 0.8, (name, person["name"])


def test_chase_camera_stays_inside_the_hall():
    film = cameras.load(Path(__file__).parents[1] / "config" / "film.yaml")
    chase = cameras.Chase(film["cameras"]["chase"], LAYOUT)
    # Back to the west wall: the camera has to close in instead of leaving the building.
    x, y, *_ = chase.update(-11.5, -5.5, 0.0, 0.0)
    assert -11.8 < x <= -11.5 and y == -5.5


def test_chase_camera_keeps_the_robot_in_the_picture_next_to_a_wall():
    film = cameras.load(Path(__file__).parents[1] / "config" / "film.yaml")
    settings, image = cameras.settings(cameras.LIVE, film)
    half = math.atan(math.tan(settings["fov"] / 2) * image["height"] / image["width"])
    for x in (-11.5, -11.2, -10.5, -9.0):
        cx, cy, cz, _, pitch, _ = cameras.Chase(settings, LAYOUT).update(x, -5.5, 0.0, 0.0)
        to_robot = math.atan2(cz - 0.15, math.dist((cx, cy), (x, -5.5)))
        assert abs(to_robot - pitch) < half, x


@pytest.mark.parametrize("layout", HALLS)
def test_the_table_and_its_boxes_come_with_the_arm(tmp_path, layout):
    def names(world):
        return {model.get("name") for model in ElementTree.parse(world).getroot().iter("model")}

    extra = {"pick_up_table", "red_box", "blue_box", "green_box"}
    assert not extra & names(world_gen.generate(layout, tmp_path))
    assert extra <= names(world_gen.generate(layout, tmp_path, arm=True))


@pytest.mark.parametrize("layout", HALLS)
def test_boxes_stand_on_their_table_with_room_for_the_fingers(layout):
    (table,) = layout_lib.stations(layout)
    poses = list(layout_lib.item_poses(layout).values())
    for x, y, z, _ in poses:
        assert z == table.size_z and table.distance(x, y) == 0.0
    for a, b in ((poses[0], poses[1]), (poses[1], poses[2])):
        assert math.dist(a[:2], b[:2]) - layout_lib.ITEM_SIZE[0] >= 0.1


@pytest.mark.parametrize("layout", HALLS)
def test_the_table_leaves_room_to_stand_in_front_of_it(layout):
    (table,) = layout_lib.stations(layout)
    others = layout_lib.all_boxes(layout)
    c, s = math.cos(table.yaw), math.sin(table.yaw)
    ahead = table.size_x / 2 + 0.85
    x, y = table.x + ahead * c, table.y + ahead * s
    assert min(box.distance(x, y) for box in others) > 0.6
    for mover in layout["people"] + layout.get("vehicles", []):
        for (x0, y0), (x1, y1) in itertools.pairwise(mover["route"]):
            assert min(math.hypot(x0 + (x1 - x0) * i / 50 - x, y0 + (y1 - y0) * i / 50 - y)
                       for i in range(51)) > 1.5  # fmt: skip
