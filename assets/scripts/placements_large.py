"""Write config/placements_large.json of rover_gazebo: where every mesh goes in the large warehouse.

usage: python placements_large.py      (needs pyyaml)

Groups as in placements.py, which this uses. Props are placed from warehouse_large.yaml.
"""

import itertools
import json
import math
import random

import placements
import yaml
from placements import (
    ASSETS,
    PAINT_Z,
    PLATE,
    inlays,
    items,
    markings,
    outline,
    plate_bottom,
    put,
    rect,
    square,
)

LAYOUT = ASSETS.parent / "src/rover_gazebo/config/warehouse_large.yaml"
DOORS = (-10.0, -4.0, 2.0)  # y of the dock doors in the east wall; the first one is open
TRUCK_BED = 16.62  # x of its rear edge
LOADS = {  # of a rack, with their shares
    "load_cartons_a": 3,
    "load_cartons_b": 2,
    "load_cartons_c": 2,
    "load_printed": 3,
    "load_mixed": 3,
    "load_wrapped": 3,
    "load_totes": 2,
    "load_sacks": 1.5,
    "load_drums": 0.7,
    "load_pallets": 0.5,
}
FLAT = ("load_cartons_a", "load_wrapped")  # flat tops that carry a second pallet
STACKS = ("load_cartons_b", "load_cartons_c", "load_printed", "load_mixed", "load_wrapped",
          "load_sacks")  # fmt: skip
LEVEL = 0.987  # of build_world_large.py

# Wall panels with a printed board: free of furniture, and not beside a sign.
BOARDS = ((-3.0, -14.0), (1.0, -14.0), (9.0, -14.0), (-9.0, -14.0), (-3.0, 14.0), (7.0, 14.0),
          (15.0, 14.0), (-16.0, 1.0), (-16.0, -3.0), (-16.0, -11.0))  # fmt: skip


def racks(layout):
    rng = random.Random(23)
    last = None
    for rack in layout["racks"]:
        if not rack["name"].startswith("rack_"):
            continue
        x, y, yaw = rack["pose"]
        bays = round(rack["size"][1] / placements.BAY)
        put(f"rack_high_{bays}", x, y, yaw=yaw)
        for bay in range(bays):
            centre = placements.BAY * (bay + 0.5 - bays / 2)
            for half in (-0.515, 0.515):
                for level in range(4):
                    # The floor level stays full: it is what the lidar and depth camera see.
                    if level and rng.random() < 0.3:
                        continue
                    names = [name for name in LOADS if name != last]
                    model = last = rng.choices(names, weights=[LOADS[n] for n in names])[0]
                    v = centre + half
                    x1, y1 = x - v * math.sin(yaw), y + v * math.cos(yaw)
                    put(model, x1, y1, level * LEVEL, yaw + rng.choice((0.0, math.pi)))


def bulk(layout):
    """Blocks of pallets, one or two high."""
    rng = random.Random(7)
    for block in layout["racks"]:
        if not block["name"].startswith("bulk_"):
            continue
        x, y, yaw = block["pose"]
        sx, sy, sz = block["size"]
        nx, ny, layers = round(sx / 1.0), round(sy / 1.04), round(sz / 0.8)
        for i in range(nx):
            for j in range(ny):
                u = (i + 0.5) * sx / nx - sx / 2
                v = (j + 0.5) * sy / ny - sy / 2
                for layer in range(layers):
                    model = rng.choice(FLAT if layer < layers - 1 else STACKS)
                    x1 = x + u * math.cos(yaw) - v * math.sin(yaw)
                    y1 = y + u * math.sin(yaw) + v * math.cos(yaw)
                    put(model, x1, y1, layer * 0.766, yaw + rng.choice((0.0, math.pi)))


def walls_and_clutter(layout):
    for box in layout["low_obstacles"]:
        x, y, yaw = box["pose"]
        sx, sy, _ = box["size"]
        if box["name"].startswith("pallet"):
            put("pallet_eur", x, y, yaw=yaw + (math.pi / 2 if sx < sy else 0.0))
        else:
            put("carton_small", x, y, yaw=yaw)
    for wall in layout["walls"]:
        x, y, yaw = wall["pose"]
        sx, sy = wall["size"][:2]
        kind = "cold_wall" if wall["name"].startswith("cold") else "office_glass"
        turn = 0.0 if sx < sy else math.pi / 2
        own = wall["name"] == "charging_screen"
        model = wall["name"] if own else f"{kind}_{round(1000 * max(sx, sy))}"
        put(model, x, y, yaw=yaw + turn)
    put("cold_door", -11.5, 7.1, yaw=-math.pi / 2, group="detail")
    put("cold_unit", -16.0, 12.6, group="detail")


def shell(layout):
    width, depth = layout["size"]
    kinds = itertools.cycle(("wall_panel_safety", "wall_panel_packing", "wall_panel_notice"))

    def panel(x, y, yaw):
        model = next(kinds) if (x, y) in BOARDS else "wall_panel"
        put(model, x, y, yaw=yaw, group="shell")

    for i in range(round(width / 2)):
        x = -width / 2 + 1 + 2 * i
        panel(x, depth / 2, -math.pi / 2)
        panel(x, -depth / 2, math.pi / 2)
    for i in range(round(depth / 2)):
        y = -depth / 2 + 1 + 2 * i
        panel(-width / 2, y, 0.0)
        if all(abs(y - door) > 2 for door in DOORS):
            put("wall_panel", width / 2, y, yaw=math.pi, group="shell")
    for door in DOORS:
        number = DOORS.index(door) + 1
        model = "dock_door_open" if number == 1 else f"dock_door_{number}"
        put(model, width / 2, door, yaw=math.pi, group="shell")
        put("dock_shelter", width / 2, door, yaw=math.pi, group="shell")
    for i in range(1, round(width / 4)):
        x = -width / 2 + 4 * i
        put("wall_column", x, depth / 2, yaw=-math.pi / 2, group="shell")
        put("wall_column", x, -depth / 2, yaw=math.pi / 2, group="shell")
    for i in range(1, round(depth / 4)):
        y = -depth / 2 + 4 * i
        put("wall_column", -width / 2, y, group="shell")
        if all(abs(y - door) > 2 for door in DOORS):
            put("wall_column", width / 2, y, yaw=math.pi, group="shell")
    for x in layout["lamps"]["x"]:
        put("ceiling_truss_large", x, 0.0, group="shell")
    put("roof_large", 0.0, 0.0, group="shell")
    for x in (-8.0, 0.0, 8.0):
        for y in (-13.9, -7.0, 0.0, 7.0, 13.9):
            put("roof_purlin_large", x, y, group="shell")


def truck(layout):
    """Outside, its bed level with the floor. In the shell, which casts no shadows: light gets in.

    The robot can not get there: the dock gate is a prop, and the outer wall behind it is one
    collision box without a gap.
    """
    y = DOORS[0]
    put("dock_yard", layout["size"][0] / 2, 0.0, group="shell")
    put("daylight_sky", 0.0, 0.0, group="shell")
    put("facade_docks", layout["size"][0] / 2, 0.0, group="shell")
    put("facade_side", 0.0, -layout["size"][1] / 2, yaw=-math.pi / 2, group="shell")
    put("box_truck", TRUCK_BED, y, group="shell")
    load = [  # model, distance from the rear edge, side, height, yaw
        ("load_printed", 2.6, 0.57, 0.0, 0.0),
        ("load_drums", 2.62, -0.56, 0.0, 0.0),
        ("load_totes", 3.68, 0.56, 0.0, math.pi),
        ("load_cartons_a", 3.7, -0.57, 0.0, 0.0),
        ("load_sacks", 4.75, 0.57, 0.0, math.pi),
        ("load_wrapped", 4.75, -0.57, 0.0, 0.0),
        ("load_wrapped", 4.75, -0.57, 0.766, 0.0),
        ("load_cartons_a", 5.65, 0.57, 0.0, 0.0),
        ("load_mixed", 5.65, 0.57, 0.766, 0.0),
        ("load_cartons_b", 5.65, -0.57, 0.0, math.pi),
        ("load_cartons_c", 5.65, -0.57, 0.766, 0.0),
    ]
    for model, along, side, z, yaw in load:
        put(model, TRUCK_BED + along, y + side, z, yaw, group="shell")
    put("carton_small", TRUCK_BED + 1.45, y + 0.92, yaw=0.2, group="shell")


def signs(layout):
    """Frames, and brackets towards whatever carries the sign."""
    carriers = [
        (x, y, yaw, *item["size"][:2])
        for group in ("walls", "racks", "props")
        for item in layout[group]
        for x, y, yaw in [item["pose"]]
    ]

    def gap(px, py, carrier):
        x, y, yaw, sx, sy = carrier
        c, s = math.cos(yaw), math.sin(yaw)
        u, v = c * (px - x) + s * (py - y), -s * (px - x) + c * (py - y)
        return math.hypot(max(abs(u) - sx / 2, 0), max(abs(v) - sy / 2, 0))

    for sign in layout["signs"]:
        x, y, yaw = sign["pose"]
        middle = plate_bottom(sign) + PLATE[2] / 2
        put("sign_frame", x, y, middle, yaw, group="detail")
        if not sign.get("two_sided"):
            back = x - 0.03 * math.cos(yaw), y - 0.03 * math.sin(yaw)
            assert (
                min(gap(*back, c) for c in carriers) == 0
            ), f"sign {sign['label']} hangs in the air"
            continue
        ends = [
            (x - side * 0.2 * math.sin(yaw), y + side * 0.2 * math.cos(yaw)) for side in (1, -1)
        ]
        reach = [min(gap(*end, c) for c in carriers) for end in ends]
        assert min(reach) < 0.06, f"sign {sign['label']} hangs in the air"
        turn = 0.0 if reach[0] < reach[1] else math.pi
        put("sign_bracket", x, y, middle, yaw + turn, group="detail")


def letters(layout):
    """The letter of each area, large on the wall it lies at. Area E hangs from the roof."""
    x, y = (size / 2 for size in layout["size"])
    south, west, north, east = math.pi / 2, 0.0, -math.pi / 2, math.pi
    for letter, *at, yaw in (
        ("a", -4.1, y, north),
        ("b", -x, 0.0, west),
        ("c", -2.0, -y, south),
        ("d", x, -7.0, east),
        ("f", -10.0, y, north),
        ("g", 14.0, y, north),
        ("h", x, 5.0, east),
    ):
        put(f"wall_letter_{letter}", *at, yaw=yaw, group="shell")
    put("hanging_letter_e", 2.0, 2.4, yaw=math.pi / 2, group="shell")


def lane(material, route, half, w=0.07):
    """Two lines beside every leg of a route along the axes."""
    for (x0, y0), (x1, y1) in zip(route, route[1:], strict=False):
        x0, x1 = sorted((x0, x1))
        y0, y1 = sorted((y0, y1))
        for side in (-half, half):
            if y0 == y1:
                rect(material, x0, y0 + side - w / 2, x1, y0 + side + w / 2)
            else:
                rect(material, x0 + side - w / 2, y0, x0 + side + w / 2, y1)


def floor_markings(layout):
    for rack in layout["racks"]:
        x, y, yaw = rack["pose"]
        sx, sy = rack["size"][:2]
        if yaw:
            sx, sy = sy, sx
        if rack["name"].startswith("rack_"):
            for side in (-1, 1):
                if yaw:
                    y1 = y + side * (sy / 2 + 0.3)
                    if abs(y1) < layout["size"][1] / 2:
                        rect("marking_yellow", x - sx / 2, y1 - 0.04, x + sx / 2, y1 + 0.04)
                elif (rack["name"], side) not in {("rack_2", 1), ("rack_3", -1)}:
                    x1 = x + side * (sx / 2 + 0.3)
                    rect("marking_yellow", x1 - 0.04, y - sy / 2 - 0.3, x1 + 0.04, y + sy / 2 + 0.3)
        else:
            outline("marking_white", *(x - sx / 2 - 0.15, y - sy / 2 - 0.15),
                    *(x + sx / 2 + 0.15, y + sy / 2 + 0.15), 0.06)  # fmt: skip
    for person in layout["people"]:
        lane("marking_white", person["route"], 0.55)
    for vehicle in layout["vehicles"]:
        lane("marking_yellow", vehicle["route"], 0.7, 0.09)
    # Dock aprons with diagonal hazard stripes. The first has the leveller, and staging lanes.
    for door in DOORS[1:]:
        outline("marking_yellow", 14.2, door - 1.85, 15.9, door + 1.85, 0.09)
        for k in range(8):
            y = door - 1.76 + k * 0.4
            stripe = [[14.29, y], [15.81, y + 0.36], [15.81, y + 0.52], [14.29, y + 0.16]]
            markings.append(["marking_yellow", stripe, PAINT_Z])
    for y in (-11.45, -8.55):
        rect("marking_yellow", 9.2, y - 0.045, 15.8, y + 0.045)
    for x in (9.2, 13.3):
        rect("marking_yellow", x - 0.045, -11.45, x + 0.045, -8.55)
    outline("marking_yellow", 12.55, 5.35, 15.85, 6.85, 0.07)  # where the forklift parks
    # Charging bays, packing cell and the thresholds of the two rooms.
    for x in (-14.9, -12.8, -10.7):
        outline("marking_white", x - 0.6, -13.6, x + 0.6, -12.2, 0.05)
    outline("marking_white", -2.7, -13.9, 2.7, -9.1)
    for x0, x1, y0, y1 in ((-12.4, -10.6, 6.2, 6.9), (10.4, 12.2, 6.2, 6.9)):
        for k in range(5):
            x = x0 + 0.05 + k * (x1 - x0 - 0.1) / 5
            rect("marking_yellow", x, y0, x + 0.18, y1)
    for sign in layout["signs"][1:]:
        square(sign)


def coatings(layout):
    """Coloured walkways, the packing cell and the bays, as in placements.py."""
    # Nobody has a walkway of their own across the dock aprons.
    walkers = [p for p in layout["people"] if p["route"][0][0] < layout["size"][0] / 2 - 2]
    placements.coatings({"people": walkers, "racks": [], "bays": layout["bays"]})
    inlays.insert(0, ["coat_blue", -2.65, -13.85, 2.65, -9.15])


def main():
    layout = yaml.safe_load(LAYOUT.read_text())
    for step in (
        racks,
        bulk,
        walls_and_clutter,
        shell,
        truck,
        signs,
        letters,
        floor_markings,
        coatings,
    ):
        step(layout)
    lines = ",\n".join("  " + json.dumps(i) for i in items)
    flat = ",\n".join(
        "  " + json.dumps([m, [[round(a, 3), round(b, 3)] for a, b in p], z])
        for m, p, z in markings
    )
    LAYOUT.with_name("placements_large.json").write_text(
        f'{{\n"floor": {json.dumps(layout["size"])},\n"instances": [\n{lines}\n],\n'
        f'"inlays": {json.dumps(inlays)},\n'
        f'"markings": [\n{flat}\n]\n}}\n',
        newline="\n",
    )
    print(f"{len(items)} instances, {len(markings)} markings")


if __name__ == "__main__":
    main()
