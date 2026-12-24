"""Write assets/placements.json: where every mesh goes in the warehouse of warehouse.yaml.

usage: python placements.py      (needs pyyaml)

Both the Blender preview and the world generator can read it. Groups:
  layout  dresses a box that warehouse.yaml already has (same footprint, same collision)
  shell   walls, columns, roof and dock: on or behind the existing wall faces
  detail  flat or wall-mounted, no effect worth a collision box
  extra   new furniture: needs a collision box in warehouse.yaml before it may be used
"""

import json
import math
import random
from pathlib import Path

import yaml

ASSETS = Path(__file__).resolve().parents[1]
LAYOUT = ASSETS.parent / "src/rover_gazebo/config/warehouse.yaml"
BAY, RACK_LENGTH, DECK_Z = 2.14, 6.5, 0.931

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
    loads = ["load_cartons_a", "load_cartons_b", "load_cartons_c", "load_wrapped", "load_drums"]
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
                    model = rng.choices(loads, weights=(3, 3, 3, 2, 1))[0]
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


def extras(layout):
    put("charging_station", -12.0, -3.75, group="detail")
    put("forklift", 8.2, 7.25, group="extra")
    put("pallet_jack", 11.4, 2.7, yaw=math.pi / 2, group="extra")
    for y in (-7.55, -6.85):
        put("drum", -11.55, y, group="extra")
    put("drum", -10.85, -7.6, group="extra")
    for x, model in ((-7.4, "load_wrapped"), (-6.25, "load_cartons_a"), (5.4, "load_cartons_c")):
        put(model, x, -7.4, yaw=math.pi / 2, group="extra")
    for x, model in ((-6.2, "load_cartons_b"), (-5.05, "load_wrapped")):
        put(model, x, 7.4, yaw=math.pi / 2, group="extra")
    put("safety_barrier", 11.0, -7.0, group="extra")
    put("person_standing", 7.9, -6.45, yaw=math.pi / 2, group="extra")
    for person in layout["people"]:
        (x0, y0), (x1, y1) = person["route"]
        put(
            "person_walking",
            x0 + (x1 - x0) * 0.4,
            y0,
            yaw=math.atan2(y1 - y0, x1 - x0),
            group="person",
        )


def rect(mat, x0, y0, x1, y1):
    markings.append([mat, [[x0, y0], [x1, y0], [x1, y1], [x0, y1]]])


def outline(mat, x0, y0, x1, y1, w=0.07):
    rect(mat, x0, y0, x1, y0 + w)
    rect(mat, x0, y1 - w, x1, y1)
    rect(mat, x0, y0 + w, x0 + w, y1 - w)
    rect(mat, x1 - w, y0 + w, x1, y1 - w)


def floor_markings(layout):
    for rack in layout["racks"]:
        if rack["name"].startswith("rack_"):
            x, y = rack["pose"][:2]
            for side in (-0.8, 0.8):
                rect("marking_yellow", x + side - 0.04, y - 3.6, x + side + 0.04, y + 3.6)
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
    extras(layout)
    floor_markings(layout)
    lines = ",\n".join("  " + json.dumps(i) for i in items)
    flat = ",\n".join(
        "  " + json.dumps([m, [[round(a, 3), round(b, 3)] for a, b in p]]) for m, p in markings
    )
    (ASSETS / "placements.json").write_text(
        f'{{\n"floor": {json.dumps(layout["size"])},\n"instances": [\n{lines}\n],\n'
        f'"markings": [\n{flat}\n]\n}}\n',
        newline="\n",
    )
    print(f"{len(items)} instances, {len(markings)} markings")


if __name__ == "__main__":
    main()
