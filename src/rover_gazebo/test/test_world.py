import math
import xml.etree.ElementTree as ElementTree
from pathlib import Path

from rover_gazebo import cameras, scenery, world_gen
from rover_gazebo import layout as layout_lib

LAYOUT = layout_lib.load(Path(__file__).parents[1] / "config" / "warehouse.yaml")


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
            if model.get("name") not in ("floor", "scenery"):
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


def test_chase_camera_stays_inside_the_hall():
    film = cameras.load(Path(__file__).parents[1] / "config" / "film.yaml")
    chase = cameras.Chase(film["cameras"]["chase"], LAYOUT)
    # Back to the west wall: the camera has to close in instead of leaving the building.
    x, y, *_ = chase.update(-11.5, -5.5, 0.0, 0.0)
    assert -11.8 < x <= -11.5 and y == -5.5


def test_the_table_and_its_boxes_come_with_the_arm(tmp_path):
    def names(world):
        return {model.get("name") for model in ElementTree.parse(world).getroot().iter("model")}

    extra = {"pick_up_table", "red_box", "blue_box", "green_box"}
    assert not extra & names(world_gen.generate(LAYOUT, tmp_path))
    assert extra <= names(world_gen.generate(LAYOUT, tmp_path, arm=True))


def test_boxes_stand_on_their_table_with_room_for_the_fingers():
    (table,) = layout_lib.stations(LAYOUT)
    poses = list(layout_lib.item_poses(LAYOUT).values())
    for x, y, z, _ in poses:
        assert z == table.size_z and table.distance(x, y) == 0.0
    for a, b in ((poses[0], poses[1]), (poses[1], poses[2])):
        assert math.dist(a[:2], b[:2]) - layout_lib.ITEM_SIZE[0] >= 0.1


def test_the_table_leaves_room_to_stand_in_front_of_it():
    (table,) = layout_lib.stations(LAYOUT)
    others = layout_lib.all_boxes(LAYOUT)
    c, s = math.cos(table.yaw), math.sin(table.yaw)
    ahead = table.size_x / 2 + 0.85
    x, y = table.x + ahead * c, table.y + ahead * s
    assert min(box.distance(x, y) for box in others) > 0.6
    for person in LAYOUT["people"]:
        (x0, y0), (x1, y1) = person["route"]
        assert min(math.hypot(x0 + (x1 - x0) * i / 50 - x, y0 + (y1 - y0) * i / 50 - y)
                   for i in range(51)) > 1.5  # fmt: skip
