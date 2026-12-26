"""Generate the meshes that only the large warehouse has.

Also runs with the bpy package from PyPI: python build_world_large.py. Uses the textures of the
current warehouse, so nothing new is downloaded. Origins as in build_world.py.
"""

import json
import math
import sys
from pathlib import Path

import bpy  # isort: skip  (first, or the bpy package has no mathutils yet)
from mathutils import Matrix

sys.path.insert(0, str(Path(__file__).parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src/rover_gazebo"))
import build_dock  # noqa: E402
import build_outside  # noqa: E402
import build_world as base  # noqa: E402
import lib  # noqa: E402

from rover_gazebo import gait  # noqa: E402

ASSETS = {}
WIDTH, DEPTH = 32.0, 28.0


def asset(fn):
    ASSETS[fn.__name__] = fn
    return fn


# ------------------------------------------------------------------------------------- racking


def high_rack(bays, m):
    """3.9 m high, 1.0 m deep (x), `bays` bays along y: floor level and three beam levels."""
    length = bays * base.BAY + 0.08
    posts = [-length / 2 + 0.04 + i * base.BAY for i in range(bays + 1)]
    for y in posts:
        for x in (-0.465, 0.465):
            lib.box((0.065, 0.08, 3.9), (x, y, 1.95), m["blue"], bevel=0)
            lib.box((0.11, 0.11, 0.012), (x * 0.99, y, 0.006), m["dark"], bevel=0)
        for z in (0.2, 1.1, 2.0, 2.9, 3.8):
            lib.beam((-0.43, y, z), (0.43, y, z), 0.028, m["blue"])
        for k, z in enumerate((0.2, 1.1, 2.0, 2.9)):
            side = 0.43 if k % 2 else -0.43
            lib.beam((side, y, z), (-side, y, z + 0.9), 0.022, m["blue"])
    for a, b in zip(posts, posts[1:], strict=False):
        span, mid = b - a - 0.08, (a + b) / 2
        for level in range(1, 4):
            z = level * LEVEL - 0.056
            for x in (-0.465, 0.465):
                lib.box((0.05, span, 0.09), (x, mid, z), m["orange"], bevel=0)
            for x in (-0.3, 0.0, 0.3):
                lib.box((0.02, span, 0.012), (x, mid, z + 0.039), m["zinc"], bevel=0)
    # Collision guards round the corner posts, yellow like the floor lines.
    for y in (posts[0], posts[-1]):
        for x in (-0.45, 0.45):
            lib.box((0.1, 0.08, 0.4), (x, y, 0.2), m["yellow"], bevel=0)
    for end, facing in ((-length / 2 - 0.001, "-y"), (length / 2 + 0.001, "+y")):
        lib.decal(0.07, 0.035, (-0.465, end, 1.45), base.picture("plate_load"), facing)


LEVEL = 0.987  # metres between beam levels, more than a load of 0.8 m and the beam


@asset
def rack_high_3(m):
    high_rack(3, m)


@asset
def rack_high_2(m):
    high_rack(2, m)


def shelf(length, m):
    """Shelving for small parts, `length` along x, 0.6 deep, 2 m high, closed at the bottom."""
    bays = round(length)
    lib.box((length, 0.6, 0.36), (0, 0, 0.18), m["grey"], bevel=0.004)  # the lidar sees this plinth
    for i in range(bays + 1):
        x = -length / 2 + 0.02 + i * (length - 0.04) / bays
        lib.box((0.04, 0.58, 1.64), (x, 0, 1.18), m["dark"], bevel=0)
    colours = ("blue", "yellow", "red", "green")
    for level, z in enumerate((0.38, 0.78, 1.18, 1.58, 1.98)):
        lib.box((length, 0.6, 0.02), (0, 0, z), m["zinc"], bevel=0)
        if z > 1.9:
            continue
        for i in range(bays * 3):
            x = -length / 2 + (i + 0.5) * length / (bays * 3)
            kind = (i * 7 + level * 5 + round(length)) % 9
            if kind == 0:
                continue  # an empty place
            for y in (-0.145, 0.145):
                size = (length / (bays * 3) - 0.05, 0.27, 0.14 + 0.04 * (kind % 3))
                mat = m[colours[(i // 3 + level) % 4]]
                lib.box(size, (x, y, z + 0.01 + size[2] / 2), mat, bevel=0)
                hole = (size[0] - 0.03, 0.24, 0.002)
                lib.box(hole, (x, y, z + 0.012 + size[2]), m["black"], bevel=0)


@asset
def shelf_long(m):
    shelf(4.0, m)


@asset
def shelf_short(m):
    shelf(3.0, m)


# ---------------------------------------------------------------------------------- packing area


def conveyor(length, m):
    """Roller conveyor along x, 0.7 wide, 0.85 high, with side skirts to the floor."""
    for y in (-0.325, 0.325):
        lib.box((length, 0.05, 0.62), (0, y, 0.36), m["grey"], bevel=0.006)
        lib.box((length, 0.05, 0.12), (0, y, 0.75), m["orange"], bevel=0.008)
        lib.box((length, 0.02, 0.05), (0, y, 0.025), m["dark"], bevel=0)
    for x in (-length / 2 + 0.01, length / 2 - 0.01):
        lib.box((0.02, 0.6, 0.72), (x, 0, 0.36), m["dark"], bevel=0)
    count = round(length / 0.12)
    for k in range(count):
        x = -length / 2 + (k + 0.5) * length / count
        lib.cylinder(0.028, 0.6, (x, 0, 0.77), m["zinc"], axis="y", segments=8)
    spots = [-0.4, -0.22, -0.05, 0.17, 0.39] if length > 5.5 else [-0.3, 0.02, 0.34]
    for k, spot in enumerate(spots):
        size = ((0.45, 0.32, 0.28), (0.35, 0.30, 0.18), (0.34, 0.34, 0.34))[k % 3]
        yaw = (0.08, -0.12, 0.05, 0.2, -0.04)[k]
        center = (spot * length, (-1) ** k * 0.05, 0.8 + size[2] / 2)
        base.carton_box(size, center, "badcb"[k], yaw)


@asset
def conveyor_long(m):
    conveyor(6.0, m)


@asset
def conveyor_short(m):
    conveyor(5.04, m)


@asset
def stretch_wrapper(m):
    """Pallet wrapper, 2.2 (x) x 1.5: a turntable with a wrapped load and a mast."""
    lib.box((2.2, 1.5, 0.3), (0, 0, 0.15), m["dark"], bevel=0.02)
    lib.cylinder(0.72, 0.04, (-0.3, 0, 0.32), m["steel"], segments=40, bevel=0.006)
    for i in range(2):
        for j in range(2):
            for k in range(3):
                center = (-0.3 + (i - 0.5) * 0.46, (j - 0.5) * 0.46, 0.34 + 0.15 + k * 0.3)
                base.carton_box((0.45, 0.45, 0.295), center, "abd"[(i + j + k) % 3])
    lib.box((0.3, 0.4, 2.0), (0.85, 0, 1.3), m["yellow"], bevel=0.02)
    lib.box((0.16, 0.3, 0.55), (0.62, 0, 0.95), m["grey"], bevel=0.02)
    lib.cylinder(0.06, 0.5, (0.53, 0, 0.95), m["white"], segments=16)
    lib.box((0.05, 0.3, 0.22), (1.02, 0, 1.45), m["black"], bevel=0.008)
    screen = base.picture("plate_screen", emit=(0.25, 0.4, 0.6), emit_strength=0.8)
    lib.decal(0.26, 0.17, (1.047, 0, 1.45), screen, "+x")
    for y, facing in ((-0.751, "-y"), (0.751, "+y")):
        lib.decal(2.0, 0.25, (0, y, 0.15), base.picture("hazard"), facing)


# --------------------------------------------------------------------------------- loading docks


@asset
def waste_container(m):
    """Open steel container for cardboard, 2.4 x 1.4 x 1.25."""
    green = m["green"]
    for y in (-0.67, 0.67):
        lib.box((2.4, 0.06, 1.15), (0, y, 0.625), green, bevel=0.01)
        for x in (-0.9, -0.3, 0.3, 0.9):
            lib.box((0.08, 0.075, 1.0), (x, y, 0.62), green, bevel=0.008)
    for x in (-1.17, 1.17):
        lib.box((0.06, 1.4, 1.15), (x, 0, 0.625), green, bevel=0.01)
    lib.box((2.4, 1.4, 0.06), (0, 0, 0.08), m["dark"], bevel=0)
    for k in range(6):
        x, y = -0.85 + 0.34 * k, (-1) ** k * 0.25
        base.carton_box((0.5, 0.4, 0.3), (x, y, 0.95 + 0.03 * (k % 3)), "abcdab"[k], 0.5 * k)
    lib.box((2.2, 1.2, 0.02), (0, 0, 0.85), base.carton_mat("a"), bevel=0)


def imported(name):
    """The mesh of a finished asset, z up as it was written."""
    before = set(bpy.data.objects)
    bpy.ops.import_scene.gltf(filepath=str(lib.MESHES / f"{name}.gltf"))
    new = list(set(bpy.data.objects) - before)
    mesh = next(o for o in new if o.type == "MESH")
    mesh.data.transform(Matrix.Rotation(-math.pi / 2, 4, "X") @ mesh.matrix_world)
    data = mesh.data
    while len(data.uv_layers) > 1:
        data.uv_layers.remove(data.uv_layers[-1])
    data.uv_layers[0].name = "Float2"  # as lib.py's boxes have it, or joining makes two sets
    for obj in new:
        bpy.data.objects.remove(obj)
    return data


def driver(x, z):
    """A person standing at x on a platform, hands forward on the steering bar."""
    parts = gait.standing(x, 0.0, 0.0)
    for side in gait.SIDES:
        _, shoulder = parts[f"{side}_upper_arm"]
        sign = gait.SIDES[side]
        upper = gait.turn_y(-0.55)
        elbow = shoulder + upper @ (gait.side_of(gait.ELBOW - gait.SHOULDER, sign))
        parts[f"{side}_upper_arm"] = (upper, shoulder)
        parts[f"{side}_forearm"] = (upper @ gait.turn_y(-0.6), elbow)
    for part, (rotation, position) in parts.items():
        mesh = imported(f"walker_{'torso_yellow' if part == 'torso' else part}")
        obj = bpy.data.objects.new(part, mesh)
        bpy.context.scene.collection.objects.link(obj)
        obj.matrix_world = Matrix.LocRotScale(
            (position[0], position[1], position[2] + z), Matrix(rotation.tolist()), None
        )


@asset
def tugger(m):
    """An electric tow tractor with its driver standing on it, 1.5 (x) x 0.7 x 2.06, front at +x."""
    body, black = m["orange"], m["black"]
    # Chassis with a low step in the middle, a skirt over the wheels and a rubber bumper.
    lib.prism(lib.rounded_rect(1.44, 0.68, 0.09), 0.1, 0.24, m["dark"], bevel=0.015)
    lib.prism(lib.rounded_rect(0.52, 0.68, 0.12, cx=0.46), 0.22, 0.62, body, bevel=0.05)
    lib.prism(lib.rounded_rect(0.42, 0.6, 0.1, cx=0.46), 0.6, 0.86, body, bevel=0.06, taper=0.03)
    lib.prism(lib.rounded_rect(0.44, 0.68, 0.08, cx=-0.5), 0.22, 0.56, body, bevel=0.04)
    lib.box((0.05, 0.62, 0.09), (0.725, 0, 0.2), m["rubber"], bevel=0.02, segments=2)
    lib.box((0.5, 0.62, 0.012), (-0.03, 0, 0.246), m["rubber"], bevel=0)
    # Dashboard, steering bar on its column, the driver's back rest.
    lib.box((0.12, 0.4, 0.05), (0.32, 0, 0.88), black, bevel=0.015, rot=(0, 0.5, 0))
    screen = base.picture("plate_screen", emit=(0.25, 0.4, 0.6), emit_strength=0.8)
    lib.decal(0.13, 0.08, (0.45, 0.0, 0.8635), screen, "+z")
    lib.beam((0.47, 0, 0.84), (0.405, 0, 1.33), 0.055, m["dark"])
    lib.cylinder(0.018, 0.5, (0.4, 0, 1.34), black, axis="y", segments=12)
    lib.box((0.07, 0.12, 0.07), (0.405, 0, 1.335), black, bevel=0.02)
    for y in (-0.28, 0.28):
        lib.cylinder(0.02, 0.62, (-0.34, y, 0.85), black, segments=10)
    lib.box((0.05, 0.6, 0.2), (-0.34, 0, 1.08), black, bevel=0.02, segments=2)
    # Tow hitch, a carton on the rear deck, beacon, lights, stripes.
    lib.cylinder(0.03, 0.14, (-0.72, 0, 0.3), m["zinc"], segments=12)
    base.carton_box((0.3, 0.42, 0.24), (-0.53, 0.03, 0.68), "e", 0.0)
    beacon = lib.flat("beacon", (1, 0.55, 0.05), 0.2, emit=(1, 0.5, 0.0), emit_strength=2)
    lib.cylinder(0.014, 0.5, (0.6, 0.24, 1.08), m["dark"], segments=8)
    lib.cylinder(0.045, 0.08, (0.6, 0.24, 1.36), beacon, segments=16, bevel=0.01)
    lamp = lib.flat("headlamp", (0.95, 0.95, 0.9), 0.1, emit=(1, 0.97, 0.9), emit_strength=1.5)
    red = lib.flat("tail_lamp", (0.8, 0.03, 0.02), 0.25, emit=(1, 0.05, 0.03), emit_strength=2)
    for y in (-0.21, 0.21):
        lib.cylinder(0.05, 0.02, (0.722, y, 0.47), black, axis="x", segments=20)
        lib.cylinder(0.04, 0.026, (0.722, y, 0.47), lamp, axis="x", segments=20)
        lib.box((0.012, 0.09, 0.05), (-0.72, y, 0.46), red, bevel=0)
        side = 1 if y > 0 else -1
        for x in (-0.5, 0.47):
            at = (x, side * 0.31, 0.13)
            lib.cylinder(0.13, 0.08, at, m["rubber"], axis="y", segments=24, bevel=0.012)
            hub = (x, side * 0.35, 0.13)
            lib.cylinder(0.06, 0.012, hub, m["zinc"], axis="y", segments=16)
        facing = "+y" if side > 0 else "-y"
        lib.decal(0.4, 0.1, (0.46, side * 0.3412, 0.31), base.picture("hazard"), facing)
    driver(-0.06, 0.25)


# -------------------------------------------------------------------------- rooms, posts, office


@asset
def sign_post(m):
    """A post in a yellow guard that carries a sign, 0.3 x 0.3 x 2.4."""
    lib.box((0.3, 0.3, 0.9), (0, 0, 0.45), m["yellow"], bevel=0.02)
    for z in (0.35, 0.65):
        lib.box((0.304, 0.304, 0.08), (0, 0, z), m["black"], bevel=0)
    lib.box((0.12, 0.12, 1.5), (0, 0, 1.65), m["grey"], bevel=0.006)


@asset
def filing_cabinet(m):
    """1.6 (x) x 0.5 x 1.3, drawers on both long sides."""
    lib.box((1.6, 0.5, 1.3), (0, 0, 0.65), m["white"], bevel=0.008)
    for side in (-1, 1):
        for x in (-0.53, 0, 0.53):
            for z in (0.2, 0.52, 0.84, 1.14):
                lib.box((0.5, 0.012, 0.27), (x, side * 0.25, z), m["grey"], bevel=0)
                lib.box((0.14, 0.03, 0.018), (x, side * 0.255, z + 0.08), m["zinc"], bevel=0)


for _length in (7000, 3800, 1340):  # office walls along y, the panes are added by scenery.py
    ASSETS[f"office_glass_{_length}"] = lambda m, n=_length: base.partition(n / 1000, m)


def cold_wall(length, m):
    """Insulated panel along y, 0.2 thick and 2.8 high, with a kick rail."""
    panel = lib.flat("cold_panel", (0.86, 0.90, 0.93), 0.35)
    count = max(1, round(length / 1.15))
    for k in range(count):
        width = length / count
        y = -length / 2 + (k + 0.5) * width
        lib.box((0.18, width - 0.012, 2.72), (0, y, 1.42), panel, bevel=0.006)
    lib.box((0.2, length, 0.3), (0, 0, 0.15), m["zinc"], bevel=0.004)
    lib.box((0.2, length, 0.06), (0, 0, 2.8), m["zinc"], bevel=0)
    lib.box((0.186, length, 0.1), (0, 0, 1.6), m["blue"], bevel=0)


for _length in (7000, 3600, 2500):
    ASSETS[f"cold_wall_{_length}"] = lambda m, n=_length: cold_wall(n / 1000, m)


@asset
def charging_screen(m):
    """The screen behind the charging station's sign, along y, 0.12 thick, 2.6 long, 1.5 high."""
    for y in (-1.27, -0.43, 0.43, 1.27):
        lib.box((0.12, 0.06, 1.5), (0, y, 0.75), m["grey"], bevel=0.004)
    for y in (-0.85, 0.0, 0.85):
        lib.box((0.08, 0.78, 1.02), (0, y, 0.93), m["white"], bevel=0.004)
    lib.box((0.12, 2.6, 0.05), (0, 0, 1.475), m["grey"], bevel=0.004)
    lib.box((0.1, 2.48, 0.32), (0, 0, 0.22), m["yellow"], bevel=0.004)


@asset
def cold_door(m):
    """Frame over the 1.8 m doorway of the cold room, along y, with a rolled-up curtain."""
    lib.box((0.24, 1.8, 0.45), (0, 0, 2.6), m["blue"], bevel=0.02)
    lib.cylinder(0.13, 1.74, (0.16, 0, 2.5), m["white"], axis="y", segments=20)
    lamp = lib.flat("led_green", (0.1, 0.9, 0.4), 0.3, emit=(0.15, 1.0, 0.45), emit_strength=4)
    lib.box((0.26, 0.2, 0.06), (0, 0, 2.7), lamp, bevel=0)


@asset
def cold_unit(m):
    """Evaporator under the ceiling of the cold room; origin on the floor, back at x = 0."""
    lib.box((0.6, 2.2, 0.5), (0.3, 0, 2.5), m["white"], bevel=0.02)
    for y in (-0.7, 0.0, 0.7):
        lib.cylinder(0.21, 0.03, (0.605, y, 2.5), m["dark"], axis="x", segments=24)
        lib.cylinder(0.05, 0.05, (0.61, y, 2.5), m["zinc"], axis="x", segments=12)


# ------------------------------------------------------------------------------ building shell


@asset
def ceiling_truss_large(m):
    """A 28 m roof truss along y with four high-bay lamps. Origin on the floor below it."""
    steel, low, high = m["grey"], 4.55, 5.15
    for z in (low, high):
        lib.box((0.08, DEPTH + 0.4, 0.08), (0, 0, z), steel, bevel=0)
    count = 28
    for k in range(count):
        a, b = -DEPTH / 2 + DEPTH * k / count, -DEPTH / 2 + DEPTH * (k + 1) / count
        lib.beam((0, a, low), (0, (a + b) / 2, high), 0.045, steel)
        lib.beam((0, (a + b) / 2, high), (0, b, low), 0.045, steel)
    glow = lib.flat("highbay_light", (1.0, 0.97, 0.9), 0.4, emit=(1.0, 0.96, 0.88), emit_strength=6)
    for y in (-10.5, -3.5, 3.5, 10.5):
        lib.cylinder(0.012, 0.22, (0, y, low - 0.15), m["dark"], segments=8)
        lib.cylinder(0.09, 0.1, (0, y, low - 0.28), m["dark"], segments=16)
        lib.cylinder(0.27, 0.14, (0, y, low - 0.4), m["zinc"], segments=24, radius2=0.11)
        lib.cylinder(0.235, 0.012, (0, y, low - 0.475), glow, segments=24)


@asset
def roof_purlin_large(m):
    """An 8 m tie between two trusses, along x."""
    lib.box((8.0, 0.06, 0.1), (0, 0, 5.22), m["grey"])


@asset
def roof_large(m):
    """The roof deck of the 32 x 28 m hall with translucent skylights."""
    z = base.ROOF
    lib.box((WIDTH + 0.4, DEPTH + 0.4, 0.04), (0, 0, z + 0.02), lib.surface("cladding"), bevel=0)
    sky = lib.flat("skylight", (0.86, 0.91, 0.97), 0.6, emit=(0.8, 0.88, 1.0), emit_strength=1)
    for x in (-8.0, 0.0, 8.0):
        lib.box((1.1, DEPTH - 2.4, 0.012), (x, 0, z - 0.004), sky, bevel=0)
        for k in range(16):
            lib.box((1.14, 0.05, 0.03), (x, -12.75 + 1.7 * k, z - 0.01), m["grey"], bevel=0)
    for y in (-7.0, 7.0):
        lib.cylinder(0.17, WIDTH - 0.4, (0, y, z - 0.28), m["zinc"], axis="x", segments=18)


def layout_data():
    path = lib.REPO / "src/rover_gazebo/config/placements_large.json"
    return json.loads(path.read_text())


base.layout_data = layout_data  # the floor of build_world.py, for this hall
ASSETS["floor_large"] = base.floor
for _coat in ("coat_green", "coat_blue", "coat_white"):
    ASSETS[f"floor_large_{_coat}"] = lambda m, name=_coat: base.coat(name)
for _paint in ("marking_white", "marking_yellow"):
    ASSETS[f"floor_large_{_paint}"] = lambda m, name=_paint: base.markings(name)

for _letter in "efgh":
    ASSETS[f"wall_letter_{_letter}"] = lambda m, name=_letter: base.wall_letter(f"wall_{name}")


@asset
def hanging_letter_e(m):
    """The letter of an area far from any wall, on chains from the roof, read from both sides."""
    lib.box((0.03, 1.24, 1.24), (0, 0, 3.55), lib.flat("letter_edge", (0.85, 0.86, 0.85)))
    for x, facing in ((-0.017, "-x"), (0.017, "+x")):
        lib.decal(1.16, 1.16, (x, 0, 3.55), base.picture("wall_e", rough=0.6), facing)
    for y in (-0.5, 0.5):
        lib.cylinder(0.008, base.ROOF - 4.17, (0, y, (base.ROOF + 4.17) / 2), m["zinc"], segments=6)


for _part in ("box_truck", "dock_door_open", "dock_shelter", "dock_gate"):
    asset(getattr(build_dock, _part))
for _part in ("dock_yard", "daylight_sky", "facade_docks", "facade_side"):
    asset(getattr(build_outside, _part))
for _number in (2, 3):
    ASSETS[f"dock_door_{_number}"] = lambda m, n=_number: build_dock.dock_door_numbered(m, n)


def main():
    names = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else list(ASSETS)
    for name in names:
        lib.reset()
        ASSETS[name](base.mats())
        lib.export(name)


if __name__ == "__main__":
    main()
