"""Write config/placements.json of rover_gazebo: where every mesh goes in the warehouse.

usage: python placements.py      (needs pyyaml)

Both the Blender preview and the world generator can read it. Groups:
  layout  dresses a box that warehouse.yaml already has (same footprint, same collision)
  shell   walls, columns, roof and dock: on or behind the existing wall faces
  detail  flat or wall-mounted, no effect worth a collision box

Extra furniture (the "props" of warehouse.yaml) has collision boxes and is placed from there.
"""

import json
import math
import random
from pathlib import Path

import yaml

ASSETS = Path(__file__).resolve().parents[1]
LAYOUT = ASSETS.parent / "src/rover_gazebo/config/warehouse.yaml"
BAY, RACK_LENGTH, DECK_Z = 2.14, 6.5, 0.931

PAINT_Z = 0.0025
LOW_PAINT_Z = 0.001  # numbers and arrows lie flatter: the depth camera hardly notices them

items, markings = [], []


def put(model, x, y, z=0.0, yaw=0.0, group="layout"):
    items.append(
        {
            "model": model,
            "xyz": [round(v, 3) for v in (x, y, z)],
            "yaw": round(yaw, 4),
            "group": group,
        }
    )


def racks(layout):
    rng = random.Random(11)
    loads = {
        "load_cartons_a": 3,
        "load_cartons_b": 2,
        "load_cartons_c": 2,
        "load_printed": 3,
        "load_mixed": 3,
        "load_wrapped": 3,
        "load_totes": 3,
        "load_sacks": 2,
        "load_drums": 1,
        "load_pallets": 1,
    }
    last = None
    for rack in layout["racks"]:
        if not rack["name"].startswith("rack_"):
            continue
        x, y, yaw = rack["pose"]
        put("rack_frame", x, y, yaw=yaw)
        for bay in range(3):
            centre = -RACK_LENGTH / 2 + 0.04 + BAY * (bay + 0.5)
            for half in (-0.515, 0.515):
                for level in (0.0, DECK_Z):
                    # The floor level stays full: it is what the lidar and depth camera see.
                    if level and rng.random() < 0.18:
                        continue
                    names = [name for name in loads if name != last]
                    model = last = rng.choices(names, weights=[loads[n] for n in names])[0]
                    v = centre + half
                    put(
                        model,
                        x - v * math.sin(yaw),
                        y + v * math.cos(yaw),
                        level,
                        yaw + rng.choice((0.0, math.pi)),
                    )


def furniture(layout):
    for box in layout["racks"]:
        x, y, yaw = box["pose"]
        for prefix, model in (
            ("packing_table", "packing_table"),
            ("office_desk", "office_desk"),
            ("bay_crate", "crate"),
        ):
            if box["name"].startswith(prefix):
                put(model, x, y, yaw=yaw)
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
        if sx < sy:
            put("partition_east", x, y, yaw=yaw)
        else:
            put("partition_south", x, y, yaw=yaw + math.pi / 2)


def shell(layout):
    width, depth = layout["size"]
    for i in range(round(width / 2)):
        x = -width / 2 + 1 + 2 * i
        put("wall_panel", x, depth / 2, yaw=-math.pi / 2, group="shell")
        put("wall_panel", x, -depth / 2, yaw=math.pi / 2, group="shell")
    for i in range(round(depth / 2)):
        y = -depth / 2 + 1 + 2 * i
        put("wall_panel", -width / 2, y, group="shell")
        if abs(y) > 2:
            put("wall_panel", width / 2, y, yaw=math.pi, group="shell")
    put("dock_door", width / 2, 0.0, yaw=math.pi, group="shell")
    for i in range(1, round(width / 4)):
        x = -width / 2 + 4 * i
        put("wall_column", x, depth / 2, yaw=-math.pi / 2, group="shell")
        put("wall_column", x, -depth / 2, yaw=math.pi / 2, group="shell")
    for y in (-4.0, 4.0):
        put("wall_column", -width / 2, y, group="shell")
        put("wall_column", width / 2, y, yaw=math.pi, group="shell")
    for x in (-9.0, -3.0, 3.0, 9.0):
        put("ceiling_truss", x, 0.0, group="shell")
    put("roof", 0.0, 0.0, group="shell")
    for x in (-6.0, 0.0, 6.0):
        for y in (-7.9, -2.3, 2.3, 7.9):
            put("roof_purlin", x, y, group="shell")


def signs(layout):
    width, depth = layout["size"]
    for sign in layout["signs"]:
        x, y, yaw = sign["pose"]
        put("sign_frame", x, y, 0.5, yaw, group="detail")
        # The bracket model reaches towards its own +y; turn it towards the nearest wall.
        wall = (
            (math.copysign(1, x), 0)
            if width / 2 - abs(x) < depth / 2 - abs(y)
            else (0, math.copysign(1, y))
        )
        towards = -math.sin(yaw) * wall[0] + math.cos(yaw) * wall[1]
        put("sign_bracket", x, y, 0.5, yaw if towards > 0 else yaw + math.pi, group="detail")


def letters(layout):
    """The letter of each area, large on the wall behind its sign."""
    width, depth = layout["size"]
    for sign in layout["signs"]:
        if sign["label"] not in "ABCD":
            continue
        x, y = sign["pose"][:2]
        if width / 2 - abs(x) < depth / 2 - abs(y):
            at = (math.copysign(width / 2, x), y, math.pi if x > 0 else 0.0)
        else:
            at = (x, math.copysign(depth / 2, y), -math.copysign(math.pi / 2, y))
        put(f"wall_letter_{sign['label'].lower()}", *at[:2], yaw=at[2], group="shell")


def rect(mat, x0, y0, x1, y1, z=PAINT_Z):
    markings.append([mat, [[x0, y0], [x1, y0], [x1, y1], [x0, y1]], z])


def outline(mat, x0, y0, x1, y1, w=0.07):
    rect(mat, x0, y0, x1, y0 + w)
    rect(mat, x0, y1 - w, x1, y1)
    rect(mat, x0, y0 + w, x0 + w, y1 - w)
    rect(mat, x1 - w, y0 + w, x1, y1 - w)


SEGMENTS = {  # strokes of a stencil digit in a cell of 2 x 4 units: x0, y0, x1, y1
    "top": (0.0, 3.6, 2.0, 4.0),
    "middle": (0.45, 1.8, 1.55, 2.2),
    "bottom": (0.0, 0.0, 2.0, 0.4),
    "left_up": (0.0, 2.1, 0.4, 3.5),
    "left_down": (0.0, 0.5, 0.4, 1.9),
    "right_up": (1.6, 2.1, 2.0, 3.5),
    "right_down": (1.6, 0.5, 2.0, 1.9),
}
DIGITS = {
    1: ("right_up", "right_down"),
    2: ("top", "right_up", "middle", "left_down", "bottom"),
    3: ("top", "right_up", "middle", "right_down", "bottom"),
    4: ("left_up", "right_up", "middle", "right_down"),
    5: ("top", "left_up", "middle", "right_down", "bottom"),
}


def digit(number, x, y, unit):
    """A stencil number, read by someone who looks towards +y."""
    for part in DIGITS[number]:
        x0, y0, x1, y1 = (unit * v for v in SEGMENTS[part])
        rect("marking_white", x + x0 - unit, y + y0, x + x1 - unit, y + y1, LOW_PAINT_Z)


def arrow(x, y, up):
    """A lane arrow along y, 1 m long."""
    s = 1 if up else -1
    shaft = [[x - 0.06, y - 0.5 * s], [x + 0.06, y - 0.5 * s], [x + 0.06, y + 0.12 * s]]
    head = [[x - 0.2, y + 0.12 * s], [x + 0.2, y + 0.12 * s], [x, y + 0.5 * s]]
    for points in ([*shaft, [x - 0.06, y + 0.12 * s]], head):
        markings.append(["marking_white", points if up else points[::-1], LOW_PAINT_Z])


def aisle_markings(layout):
    """A number and an arrow at the south end of every aisle between two racks."""
    racks = [r for r in layout["racks"] if r["name"].startswith("rack_")]
    racks.sort(key=lambda r: r["pose"][0])
    for number, (a, b) in enumerate(zip(racks, racks[1:], strict=False), start=1):
        x = (a["pose"][0] + b["pose"][0]) / 2
        south = a["pose"][1] - a["size"][1] / 2
        if number in DIGITS:
            digit(number, x, south + 0.15, 0.17)
        arrow(x, south + 1.7, up=bool(number % 2))


def floor_markings(layout):
    for rack in layout["racks"]:
        if rack["name"].startswith("rack_"):
            x, y = rack["pose"][:2]
            for side in (-0.8, 0.8):
                rect("marking_yellow", x + side - 0.04, y - 3.6, x + side + 0.04, y + 3.6)
    aisle_markings(layout)
    for person in layout["people"]:
        (x0, y0), (x1, _) = person["route"]
        x0, x1 = sorted((x0, x1))
        for side in (-0.55, 0.55):
            rect("marking_white", x0, y0 + side - 0.035, x1, y0 + side + 0.035)
        for end in (x0, x1 - 0.9):
            for k in range(3):
                rect("marking_white", end + k * 0.34, y0 - 0.45, end + k * 0.34 + 0.18, y0 + 0.45)
    # Dock apron: outline and diagonal hazard stripes.
    outline("marking_yellow", 10.2, -1.85, 11.9, 1.85, 0.09)
    for k in range(9):
        y = -1.76 + k * 0.4
        markings.append(
            [
                "marking_yellow",
                [[10.29, y], [10.29, y + 0.16], [11.81, y + 0.52], [11.81, y + 0.36]],
                PAINT_Z,
            ]
        )
    outline("marking_white", -11.95, -4.15, -11.15, -3.35, 0.05)
    outline("marking_white", 5.4, -6.75, 10.4, -4.55)
    for sign in layout["signs"][1:]:
        x, y = sign["pose"][:2]
        cx = x - math.copysign(0.55, x) if abs(x) > 11 else x
        cy = y - math.copysign(0.55, y) if abs(y) > 7 else y
        outline("marking_yellow", cx - 0.5, cy - 0.5, cx + 0.5, cy + 0.5, 0.06)


def main():
    layout = yaml.safe_load(LAYOUT.read_text())
    racks(layout)
    furniture(layout)
    shell(layout)
    signs(layout)
    letters(layout)
    floor_markings(layout)
    lines = ",\n".join("  " + json.dumps(i) for i in items)
    flat = ",\n".join(
        "  " + json.dumps([m, [[round(a, 3), round(b, 3)] for a, b in p], z])
        for m, p, z in markings
    )
    LAYOUT.with_name("placements.json").write_text(
        f'{{\n"floor": {json.dumps(layout["size"])},\n"instances": [\n{lines}\n],\n'
        f'"markings": [\n{flat}\n]\n}}\n',
        newline="\n",
    )
    print(f"{len(items)} instances, {len(markings)} markings")


if __name__ == "__main__":
    main()
