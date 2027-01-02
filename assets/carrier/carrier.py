"""Pictures of two designs for the Carrier, the next robot: nothing of it is built yet.

    blender -b -P assets/carrier/carrier.py -- OUT [A|B|all] [angle|side|size|all] [samples] [%]

Design A, the tower: four places one above the other, and a fork in front that turns. Design B, the
long one: two places in front and two behind, and a fork between them on a column that grows.
Units are metres, x is ahead, z up. Nothing here touches the Rover; its meshes are only shown.
"""

import math
import sys
from pathlib import Path

import bpy  # isort: skip
from mathutils import Matrix, Vector

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import build_robot  # noqa: E402
import lib  # noqa: E402

AXLE, LOW, SLOT, UPPER, DECK = 0.10, 0.07, 0.27, 0.335, 0.40  # heights
SHELF = (0.08, 0.98, 1.88)  # levels of the shelf in the pictures
CARTON = (0.56, 0.37, 0.28)


def cut(obj, *tools):
    """As in build_robot, but with what every Blender since 4.0 knows."""
    for tool in tools:
        change = obj.modifiers.new("cut", "BOOLEAN")
        change.operation, change.solver, change.object = "DIFFERENCE", "EXACT", tool
        bpy.context.view_layer.objects.active = obj
        bpy.ops.object.modifier_apply(modifier=change.name)
    return obj


def placed(matrix, build, *args, **options):
    """Whatever `build` makes, moved by `matrix`."""
    before = set(bpy.data.objects)
    build(*args, **options)
    bpy.context.view_layer.update()
    for obj in set(bpy.data.objects) - before:
        obj.matrix_basis = matrix @ obj.matrix_basis


def at(x=0.0, y=0.0, z=0.0, yaw=0.0):
    return Matrix.Translation((x, y, z)) @ Matrix.Rotation(yaw, 4, "Z")


def carton(size, kind=0):
    """A plain box with a strip of tape; the origin is the middle of its floor."""
    board = lib.flat(
        f"board{kind}", ((0.70, 0.52, 0.34), (0.63, 0.45, 0.28), (0.80, 0.78, 0.74))[kind], 0.85
    )
    tape = lib.flat("tape", (0.80, 0.68, 0.48), 0.35)
    x, y, z = size
    lib.box(size, (0, 0, z / 2), board, 0.004)
    lib.box((x + 0.001, 0.05, 0.001), (0, 0, z), tape, 0)
    for s in (-1, 1):
        lib.box((0.001, 0.05, 0.07), (s * x / 2, 0, z - 0.035), tape, 0)
    label = lib.flat("label", (0.93, 0.93, 0.92), 0.7)
    for s in (-1, 1):
        lib.box((0.10, 0.001, 0.07), (0.25 * x, s * y / 2, 0.62 * z), label, 0)


def base(m, length, width):
    """The Rover's body, larger: two halves with the lidars looking out between them."""
    half, side = length / 2, width / 2
    slab = build_robot.slab
    wells = [
        lib.cylinder(0.112, 0.10, (0, s * (side - 0.03), AXLE), m["line"], axis="y", segments=64)
        for s in (-1, 1)
    ]
    feet = [
        lib.box((0.224, 0.10, 0.11), (0, s * (side - 0.03), 0.045), m["line"], 0) for s in (-1, 1)
    ]
    cut(slab(length, width, 0.11, LOW, 0.135, m["rubber"], bevel=0.012), *wells, *feet)
    cut(slab(length - 0.008, width - 0.008, 0.106, 0.134, SLOT, m["shell"], bevel=0.016), *wells)
    for tool in (*wells, *feet):
        bpy.data.objects.remove(tool)
    slab(length - 0.04, width - 0.04, 0.09, SLOT - 0.001, SLOT + 0.003, m["deck"], bevel=0.001)
    for s in (-1, 1):
        lib.box((0.226, 0.004, 0.14), (0, s * (side - 0.082), 0.14), m["line"], 0)
        placed(
            at(0, s * (side - 0.024), AXLE) @ Matrix.Scale(AXLE / 0.075, 4), build_robot.wheel, m
        )
        for x in (-0.62 * half, 0.62 * half):
            lib.box((0.20, 0.002, 0.086), (x, s * (side - 0.0038), 0.202), m["line"], 0)
            lib.box((0.196, 0.003, 0.082), (x, s * (side - 0.0038), 0.202), m["shell"], 0)
            lib.box((0.06, 0.004, 0.012), (x, s * (side - 0.0035), 0.202), m["accent"], 0)
        for x in (-half + 0.16, half - 0.16):
            lib.cylinder(
                0.05,
                0.034,
                (x, s * (side - 0.14), 0.05),
                m["rubber"],
                axis="y",
                segments=36,
                bevel=0.004,
            )
            lib.cylinder(
                0.022, 0.038, (x, s * (side - 0.14), 0.05), m["metal"], axis="y", segments=24
            )
            lib.box((0.055, 0.05, 0.02), (x, s * (side - 0.14), 0.098), m["metal"], 0.002)
            for t in (-1, 1):
                lib.box(
                    (0.03, 0.004, 0.06), (x, s * (side - 0.14) + t * 0.021, 0.07), m["metal"], 0.001
                )
    # Lamps in front and behind.
    white = lib.flat("headlamp", (1, 1, 1), 0.2, emit=(1, 1, 1), emit_strength=3.0)
    for end, lamp in ((1, white), (-1, m["tail"])):
        x = end * (half - 0.003)
        lib.box((0.006, width - 0.24, 0.044), (x, 0, 0.212), m["gloss"], 0.0015)
        lib.box((0.005, width - 0.24, 0.005), (x + end * 0.001, 0, 0.182), m["accent"], 0)
        for s in (-1, 1):
            lib.box((0.004, 0.075, 0.018), (x + end * 0.002, s * (side - 0.17), 0.212), lamp, 0.001)
    slab(length - 0.20, width - 0.20, 0.03, SLOT, UPPER, m["line"])
    for s in (-1, 1):
        placed(at(s * (half - 0.065), s * (side - 0.065), 0.302), build_robot.lidar, m)
    slab(length - 0.008, width - 0.008, 0.106, UPPER, DECK - 0.01, m["shell"], bevel=0.010)
    slab(length - 0.03, width - 0.03, 0.096, DECK - 0.011, DECK, m["deck"], bevel=0.003)
    for s in (-1, 1):
        lib.box((length - 0.28, 0.004, 0.018), (0, s * (side - 0.0035), 0.362), m["gloss"], 0)
        lib.box((length - 0.30, 0.005, 0.010), (0, s * (side - 0.0033), 0.362), m["led"], 0)


def profile(m, x, y, z0, z1, depth=0.07, width=0.05, ring=True):
    """An upright of the mast, as the Rover's: light, with dark grooves and an orange ring."""
    place = build_robot.slab
    place(depth, width, 0.010, z0, z1, m["shell"], bevel=0.003, x=x, y=y)
    for s in (-1, 1):
        lib.box(
            (0.016, 0.001, z1 - z0 - 0.08),
            (x, y + s * (width / 2 + 0.0002), (z0 + z1) / 2),
            m["line"],
            0,
        )
    for s in (-1, 1):
        lib.box(
            (0.001, 0.016, z1 - z0 - 0.08),
            (x + s * (depth / 2 + 0.0002), y, (z0 + z1) / 2),
            m["line"],
            0,
        )
    if ring:
        place(
            depth + 0.006,
            width + 0.006,
            0.010,
            z0 + 0.62 * (z1 - z0),
            z0 + 0.62 * (z1 - z0) + 0.018,
            m["accent"],
            x=x,
            y=y,
        )


def fork(m, stroke, length, width, pulled=None, load=None):
    """Two tongues on a slide in two stages, and between them the suction plate that pulls a box
    onto them. It points along x; its middle is the turntable's. z = 0 is where a box lies."""
    half, side = length / 2, width / 2
    lib.cylinder(0.15, 0.03, (0, 0, -0.105), m["joint"], segments=64, bevel=0.004)
    lib.cylinder(0.153, 0.008, (0, 0, -0.105), m["accent"], segments=64)
    build_robot.slab(length, width, 0.03, -0.09, -0.045, m["shell"], bevel=0.006)
    lib.box((length - 0.05, width - 0.14, 0.004), (0, 0, -0.044), m["deck"], 0)
    for s in (-1, 1):
        y = s * (side - 0.03)
        lib.box((length - 0.02, 0.03, 0.05), (0, y, -0.030), m["joint"], 0.003)
        middle = stroke / 2
        lib.box((length - 0.03, 0.018, 0.034), (middle, y - s * 0.026, -0.028), m["metal"], 0.002)
        y = s * (side - 0.115)
        lib.box((length - 0.02, 0.085, 0.014), (stroke, y, -0.008), m["deck"], 0.003)
        lib.box((length - 0.05, 0.060, 0.003), (stroke, y, 0.0), m["rubber"], 0.001)
        lib.box((0.02, 0.085, 0.010), (stroke + half - 0.012, y, -0.006), m["accent"], 0.002)
        lib.box(
            (0.10, 0.16, 0.012),
            (stroke - half + 0.10, s * (side - 0.10), -0.024),
            m["joint"],
            0.002,
        )
    # The suction plate runs on a rail between the tongues.
    lib.box((length - 0.04, 0.045, 0.018), (stroke, 0, -0.014), m["metal"], 0.002)
    face = -half + 0.07 if pulled is None else pulled
    lib.box((0.05, 0.10, 0.05), (face - 0.055, 0, 0.018), m["joint"], 0.004)
    lib.box((0.022, width - 0.20, 0.15), (face - 0.042, 0, 0.100), m["shell"], 0.006, segments=2)
    lib.box((0.023, width - 0.198, 0.012), (face - 0.042, 0, 0.145), m["accent"], 0.002)
    for y in (-1, 0, 1):
        for z in (0.06, 0.125):
            lib.cylinder(
                0.022,
                0.03,
                (face - 0.015, y * (width / 2 - 0.145), z),
                m["rubber"],
                axis="x",
                segments=28,
                radius2=0.017,
            )
    if load:
        placed(at(face + load[0] / 2, 0, 0.002), carton, load)


def eye(m, x, y, z, yaw=0.0):
    """The Rover's head, with its two cameras, on a short neck."""
    lib.cylinder(0.016, 0.09, (x, y, z - 0.055), m["joint"], segments=24)
    obj = rover_part("camera")
    obj.matrix_basis = at(x, y, z, yaw) @ Matrix.Rotation(math.radians(18), 4, "Y")


def tray(m, x, y, z, length, width):
    """A place for a box: a light floor with a ribbed mat and a low rim at three sides."""
    lib.box((length, width, 0.016), (x, y, z - 0.010), m["shell"], 0.004)
    lib.box((length - 0.03, width - 0.05, 0.003), (x, y, z - 0.0015), m["rubber"], 0)
    for s in (-1, 1):
        lib.box(
            (length, 0.012, 0.036), (x, y + s * (width / 2 - 0.006), z + 0.004), m["shell"], 0.003
        )


def store(m, x, y, length, width):
    """The batteries, under the lowest place: the fork does not come down that far."""
    build_robot.slab(length, width, 0.03, DECK, 0.60, m["shell"], bevel=0.006, x=x, y=y)
    for s in (-1, 1):
        lib.box((length - 0.10, 0.002, 0.10), (x, y + s * width / 2, 0.50), m["deck"], 0)
        lib.box((length - 0.10, 0.003, 0.006), (x, y + s * width / 2, 0.44), m["accent"], 0)


def design_a(m, height, turned, stroke, loads, pulled=None, load=None):
    length, width = 1.32, 0.74
    base(m, length, width)
    mast, top = 0.07, 2.12
    for s in (-1, 1):
        profile(m, mast, s * 0.315, DECK, top, depth=0.085, width=0.06)
        lib.box((0.14, 0.10, 0.03), (mast, s * 0.305, DECK + 0.015), m["joint"], 0.006)
        profile(m, -0.60, s * 0.315, DECK, 1.96, depth=0.04, width=0.04, ring=False)
        lib.box((0.66, 0.03, 0.03), (-0.27, s * 0.315, 1.945), m["shell"], 0.004)
    lib.box((0.10, 0.70, 0.05), (mast, 0, top + 0.02), m["joint"], 0.010, segments=2)
    lib.box((0.04, 0.64, 0.03), (-0.60, 0, 1.945), m["shell"], 0.004)
    store(m, -0.29, 0, 0.60, 0.56)
    for i, size in enumerate(loads):
        z = 0.625 + i * 0.33
        tray(m, -0.29, 0, z, 0.60, 0.57)
        for s in (-1, 1):
            lib.box((0.64, 0.022, 0.03), (-0.28, s * 0.300, z - 0.018), m["joint"], 0.003)
        if size:
            placed(at(-0.29, 0, z + 0.002), carton, size, i % 3)
    # The carriage: on both uprights, with an arm in front for the turntable.
    for s in (-1, 1):
        lib.box(
            (0.13, 0.10, 0.20),
            (mast + 0.01, s * 0.315, height - 0.12),
            m["joint"],
            0.008,
            segments=2,
        )
        lib.beam(
            (mast + 0.05, s * 0.29, height - 0.165),
            (0.40, s * 0.10, height - 0.145),
            0.05,
            m["shell"],
            0.045,
        )
    lib.box((0.05, 0.60, 0.06), (mast + 0.06, 0, height - 0.19), m["shell"], 0.006)
    lib.cylinder(0.16, 0.035, (0.36, 0, height - 0.138), m["joint"], segments=64, bevel=0.005)
    placed(at(0.36, 0, height, turned), fork, m, stroke, 0.60, 0.50, pulled, load)
    eye(m, mast + 0.05, 0.0, top + 0.10)
    build_robot.stop_button(m, 0.55, 0.28, DECK)
    build_robot.stop_button(m, 0.55, -0.28, DECK)


def design_b(m, height, turned, stroke, loads, pulled=None, load=None):
    length, width, middle = 1.66, 0.86, 0.055
    base(m, length, width)
    column = -0.352
    # Three parts that slide out of each other.
    first = 1.45
    grow = max(0.0, height + 0.06 - first)
    build_robot.slab(0.22, 0.13, 0.025, DECK, DECK + 0.03, m["joint"], bevel=0.006, y=column)
    profile(m, 0, column, DECK, first, depth=0.17, width=0.10)
    profile(
        m, 0, column, first - 0.05, first + grow / 2 + 0.03, depth=0.135, width=0.078, ring=False
    )
    profile(m, 0, column, first - 0.05, first + grow + 0.05, depth=0.10, width=0.056, ring=False)
    build_robot.slab(
        0.18, 0.11, 0.02, first - 0.012, first + 0.006, m["joint"], bevel=0.003, y=column
    )
    # The carriage reaches from the column to the middle.
    lib.box((0.21, 0.13, 0.20), (0, column, height - 0.12), m["joint"], 0.010, segments=2)
    for s in (-1, 1):
        lib.beam(
            (s * 0.08, column + 0.05, height - 0.19),
            (s * 0.06, middle, height - 0.150),
            0.05,
            m["shell"],
            0.05,
        )
    lib.cylinder(0.16, 0.035, (0, middle, height - 0.138), m["joint"], segments=64, bevel=0.005)
    placed(at(0, middle, height, turned), fork, m, stroke, 0.42, 0.62, pulled, load)
    for end in (-1, 1):
        x = end * 0.585
        store(m, x, middle, 0.40, 0.64)
        for i in (0, 1):
            size = loads[(0 if end > 0 else 2) + i]
            z = (0.625, 1.10)[i]
            tray(m, x, middle, z, 0.42, 0.66)
            if size:
                placed(at(x, middle, z + 0.002, math.pi / 2), carton, size, (i + (end > 0)) % 3)
        for px in (x - 0.19, x + 0.19):  # the frame of the upper place, open towards the fork
            for s in (-1, 1):
                profile(m, px, middle + s * 0.345, DECK, 1.11, depth=0.036, width=0.03, ring=False)
        for s in (-1, 1):
            lib.box((0.416, 0.03, 0.03), (x, middle + s * 0.345, 1.095), m["joint"], 0.004)
    eye(m, 0.02, column, first + grow + 0.14)
    build_robot.stop_button(m, 0.72, -0.36, DECK)
    build_robot.stop_button(m, -0.72, -0.36, DECK)


def rover_part(name):
    before = set(bpy.data.objects)
    bpy.ops.import_scene.gltf(filepath=str(lib.ROBOT_MESHES / f"{name}.glb"))
    new = set(bpy.data.objects) - before
    mesh = next(o for o in new if o.type == "MESH")
    bpy.context.view_layer.update()
    mesh.data.transform(Matrix.Rotation(-math.pi / 2, 4, "X") @ mesh.matrix_world)
    obj = bpy.data.objects.new(name, mesh.data)
    for old in new:
        bpy.data.objects.remove(old)
    bpy.context.scene.collection.objects.link(obj)
    return obj


def rover():
    """Today's robot, without its arm."""
    parts = [
        ("body", (0, 0, 0.075)),
        ("mast", (0.025, -0.18, 0.335)),
        ("camera", (0.085, -0.18, 1.15)),
    ]
    parts += [("wheel", (0, s * 0.205, 0.075)) for s in (-1, 1)]
    parts += [("caster", (x, y, 0.03)) for x in (-0.22, 0.22) for y in (-0.14, 0.14)]
    parts += [("lidar", (s * 0.235, s * 0.18, 0.26)) for s in (-1, 1)]
    for name, where in parts:
        rover_part(name).location = where


def shelf(m, length=1.9, depth=0.62, gap=()):
    """Uprights, beams and boards; its front edge is y = 0. Boxes stand on it, but
    not at the places in `gap`."""
    blue = lib.flat("blue", (0.07, 0.20, 0.47), 0.45)
    orange = lib.flat("beam", (0.88, 0.34, 0.06), 0.45)
    board = lib.flat("shelfboard", (0.62, 0.63, 0.64), 0.6)
    for x in (-length / 2, length / 2):
        for y in (0.04, depth - 0.04):
            lib.box((0.07, 0.07, 2.5), (x, y, 1.25), blue, 0.004)
            lib.box((0.13, 0.11, 0.008), (x, y, 0.004), m["line"], 0)
        for k in range(4):
            a, b = (0.04, depth - 0.04) if k % 2 else (depth - 0.04, 0.04)
            lib.beam((x, a, 0.2 + 0.55 * k), (x, b, 0.75 + 0.55 * k), 0.025, blue)
    sizes = (CARTON, (0.40, 0.37, 0.24), (0.48, 0.37, 0.33))
    for level, z in enumerate(SHELF):
        for y in (0.02, depth - 0.02):
            lib.box((length - 0.07, 0.04, 0.075), (0, y, z - 0.055), orange, 0.003)
        lib.box((length - 0.07, depth - 0.02, 0.018), (0, depth / 2, z - 0.009), board, 0.002)
        for k, x in enumerate((-0.62, 0.0, 0.62)):
            if (level, k) in gap:
                continue
            size = sizes[(level + k) % 3]
            placed(at(x, 0.05 + size[0] / 2, z, math.pi / 2), carton, size, (level + 2 * k) % 3)


def scene(samples, percent, wide, tall):
    world = bpy.data.worlds.new("world")
    bpy.context.scene.world = world
    world.use_nodes = True
    world.node_tree.nodes["Background"].inputs[0].default_value = (0.80, 0.86, 0.95, 1)
    world.node_tree.nodes["Background"].inputs[1].default_value = 1.0
    floor = lib.flat("floor", (0.74, 0.75, 0.76), 0.6)
    lib.box((400, 400, 0.1), (0, 0, -0.05), floor, 0)
    r = bpy.context.scene.render
    r.engine = "CYCLES"
    cycles = bpy.context.scene.cycles
    cycles.device, cycles.samples = "CPU", samples
    try:
        cycles.use_denoising = True
        cycles.denoiser = "OPENIMAGEDENOISE"
    except TypeError:
        cycles.use_denoising = False
    r.threads_mode, r.threads = "FIXED", 2
    r.resolution_x, r.resolution_y, r.resolution_percentage = wide, tall, percent
    bpy.context.scene.view_settings.view_transform = "Filmic"
    bpy.context.scene.view_settings.look = "Medium High Contrast"


def lamp(where, target, power, size):
    data = bpy.data.lights.new("lamp", "AREA")
    data.energy, data.size = power, size
    obj = bpy.data.objects.new("lamp", data)
    bpy.context.scene.collection.objects.link(obj)
    obj.location = where
    obj.rotation_euler = (Vector(target) - Vector(where)).to_track_quat("-Z", "Y").to_euler()


def look(where, target, lens):
    data = bpy.data.cameras.new("camera")
    data.lens = lens
    obj = bpy.data.objects.new("camera", data)
    bpy.context.scene.collection.objects.link(obj)
    obj.location = where
    obj.rotation_euler = (Vector(target) - Vector(where)).to_track_quat("-Z", "Y").to_euler()
    bpy.context.scene.camera = obj


SMALL, TALL, LARGE = (0.40, 0.37, 0.24), (0.48, 0.37, 0.33), CARTON
DRIVING = {  # fork low and turned to the boxes, one box on it
    "A": dict(
        height=0.66,
        turned=0.0,
        stroke=0.0,
        loads=(LARGE, SMALL, (0.50, 0.40, 0.28), None),
        load=SMALL,
    ),
    "B": dict(
        height=0.66,
        turned=math.pi / 2,
        stroke=0.0,
        loads=(LARGE, SMALL, TALL, (0.55, 0.37, 0.40)),
        load=None,
    ),
}


def picture(design, view, out, samples, percent):
    lib.reset()
    m = build_robot.mats()
    small = view == "size"
    scene(samples, percent, 1200 if small else 1600, 800 if small else 1100)
    build = {"A": design_a, "B": design_b}[design]
    lamp((3.5, -3.0, 4.5), (0, 0, 0.8), 260, 2.5)
    lamp((-3.5, -2.0, 4.0), (0, 0, 0.8), 120, 3.0)
    lamp((2.0, 4.0, 4.5), (0, 0, 0.8), 110, 3.0)
    if view == "angle":
        build(m, **DRIVING[design])
        look(
            (4.1, -3.5, 2.3) if design == "A" else (3.5, 3.3, 2.1),
            (0, 0, 1.08 if design == "A" else 0.84),
            50,
        )
    elif view == "side":
        # A box is half way from the shelf onto the fork.
        middle, edge, reach = (0.0, 0.37, 0.60) if design == "A" else (0.055, 0.43, 0.42)
        front = edge + 0.16
        stroke = front - 0.03 - middle - reach / 2
        size = (0.56, 0.37, 0.28) if design == "A" else (0.37, 0.56, 0.28)
        pulled = front - middle - 0.72 * size[0]
        build(
            m,
            **{
                **DRIVING[design],
                "height": SHELF[2] + 0.004,
                "turned": math.pi / 2,
                "stroke": stroke,
                "pulled": pulled,
                "load": size,
            },
        )
        x = 0.36 if design == "A" else 0.0
        placed(at(x, front, 0), shelf, m, gap=((2, 1), (2, 2)))
        look((5.6, -1.35, 2.0), (0.1, 0.30, 1.16), 52)
    else:
        build(m, **DRIVING[design])
        placed(at(0.15, -1.15, 0), rover)
        look(
            (5.2, -4.0, 1.75),
            (0.0, -0.42, 1.12 if design == "A" else 0.82),
            55 if design == "A" else 64,
        )
    bpy.context.scene.render.filepath = str(out / f"carrier-{design.lower()}-{view}.png")
    bpy.ops.render.render(write_still=True)


def main():
    out, design, view, samples, percent = (
        *sys.argv[sys.argv.index("--") + 1 :],
        *("all", "all", "96", "100"),
    )[:5]
    for d in "AB" if design == "all" else design:
        for v in ("angle", "side", "size") if view == "all" else (view,):
            picture(d, v, Path(out).resolve(), int(samples), int(percent))


main()
