"""The open loading dock of the large warehouse and the truck behind it.

Part of build_world_large.py. The floor of the hall is level with the bed of the truck, 1.2 m
above the yard, as at real docks. So from inside one looks straight into the lit cargo box, and the
rest of the truck only shows from above. No real brands.
"""

import math

import build_world as base
import lib

YARD = -1.2  # height of the yard
LENGTH, HALF, HEIGHT = 6.2, 1.21, 2.5  # inside of the cargo box
GROUND_CLEARANCE = 0.55


def side_profile(outline, y0, y1, mat, bevel=0.0):
    """Extrude an (x, z) outline, counter-clockwise seen from -y, from y0 to y1."""
    return lib.place(lib.prism(outline, -y1, -y0, mat, bevel=bevel), rot=(math.pi / 2, 0, 0))


def wheel(x, y, m, twin=False):
    """A truck wheel on the yard, its rim turned outwards."""
    side = 1 if y > 0 else -1
    radius, z = 0.48, YARD + 0.48
    for k in range(2 if twin else 1):
        at = (x, y - side * 0.3 * k, z)
        lib.cylinder(radius, 0.27, at, m["rubber"], axis="y", segments=32, bevel=0.035)
        lib.cylinder(radius + 0.004, 0.02, at, m["black"], axis="y", segments=32)
    face = y + side * 0.13
    lib.cylinder(0.3, 0.03, (x, face, z), m["zinc"], axis="y", segments=28, bevel=0.006)
    lib.cylinder(0.235, 0.012, (x, face + side * 0.013, z), m["dark"], axis="y", segments=24)
    lib.cylinder(0.12, 0.12, (x, face + side * 0.03, z), m["zinc"], axis="y", segments=16)
    for k in range(8):
        a = math.tau * k / 8
        bolt = (x + 0.175 * math.cos(a), face + side * 0.03, z + 0.175 * math.sin(a))
        lib.cylinder(0.022, 0.05, bolt, m["zinc"], axis="y", segments=6)


def cargo_box(m):
    """Inside: ribbed walls over a plywood kick board, planks, light strips, rails for straps."""
    sheet = lib.flat("truck_sheet", (0.80, 0.82, 0.83), 0.42)
    rib = lib.flat("truck_rib", (0.70, 0.72, 0.74), 0.4)
    glow = lib.flat("truck_led", (1, 1, 1), 0.4, emit=(1.0, 0.98, 0.93), emit_strength=5)
    middle = LENGTH / 2
    planks = 12
    for k in range(planks):
        width = 2 * HALF / planks
        y = -HALF + (k + 0.5) * width
        lib.box((LENGTH, width - 0.006, 0.05), (middle, y, -0.025), m["wood"], bevel=0.003)
    lib.box((LENGTH, 2.5, 0.1), (middle, 0, -0.105), m["dark"], bevel=0)
    for side in (-1, 1):
        lib.box((LENGTH, 0.03, HEIGHT), (middle, side * (HALF + 0.015), HEIGHT / 2), sheet, bevel=0)
        for k in range(20):
            x = 0.2 + k * 0.305
            lib.box((0.05, 0.022, HEIGHT - 0.42), (x, side * 1.2, 0.36 + 1.04), rib, bevel=0.006)
        lib.box((LENGTH - 0.12, 0.03, 0.34), (middle, side * 1.2, 0.17), m["wood"], bevel=0)
        for z in (0.95, 1.65):
            lib.box((LENGTH - 0.12, 0.034, 0.075), (middle, side * 1.19, z), m["zinc"], bevel=0.006)
            for k in range(20):
                slot = (0.35 + k * 0.305, side * 1.172, z)
                lib.box((0.06, 0.004, 0.026), slot, m["black"], bevel=0)
        lib.box((LENGTH - 0.7, 0.1, 0.03), (middle, side * 0.62, HEIGHT - 0.055), glow, bevel=0)
    lib.box((0.04, 2.46, HEIGHT), (LENGTH, 0, HEIGHT / 2), sheet, bevel=0)
    for k in range(8):
        y = -1.05 + 0.3 * k
        lib.box((0.022, 0.05, HEIGHT - 0.1), (LENGTH - 0.03, y, HEIGHT / 2), rib, bevel=0.006)
    # No light of the simulator shines upwards, so the ceiling glows a little by itself.
    lit = dict(emit=(0.62, 0.62, 0.6), emit_strength=1.0)
    ceiling = lib.flat("truck_ceiling", (0.80, 0.82, 0.83), 0.5, **lit)
    lib.box((LENGTH, 2.42, 0.01), (middle, 0, HEIGHT), ceiling, bevel=0)
    for k in range(9):
        lib.box((0.05, 2.36, 0.03), (0.6 + 0.65 * k, 0, HEIGHT - 0.02), ceiling, bevel=0)
    roof = lib.flat("truck_roof", (0.58, 0.60, 0.61), 0.6)
    lib.box((LENGTH + 0.04, 2.5, 0.05), (middle, 0, HEIGHT + 0.035), roof, bevel=0.01)
    # Two straps in front of the load, with their ratchets.
    strap = lib.flat("strap", (0.86, 0.36, 0.05), 0.7)
    for z, sag in ((0.95, 0.02), (1.65, 0.03)):
        lib.beam((1.93, -1.17, z), (1.95, 0.0, z - sag), 0.006, strap, height=0.05)
        lib.beam((1.95, 0.0, z - sag), (1.93, 1.17, z), 0.006, strap, height=0.05)
        lib.box((0.05, 0.16, 0.075), (1.93, 0.42, z - sag), m["zinc"], bevel=0.006)
        lib.box((0.06, 0.05, 0.1), (1.92, 0.48, z - sag), m["black"], bevel=0.006)


def tail(m):
    """The door frame with hinges, the doors folded back along the sides, lights and bumper."""
    white = m["white"]
    for side in (-1, 1):
        lib.box((0.09, 0.1, HEIGHT + 0.12), (0, side * 1.23, HEIGHT / 2), m["zinc"], bevel=0.01)
        door = side * 1.345
        lib.box((1.18, 0.045, HEIGHT), (0.68, door, HEIGHT / 2), white, bevel=0.01)
        lib.box((1.2, 0.03, 0.03), (0.68, door, 0.02), m["black"], bevel=0)
        for x in (0.95, 1.12):  # locking bars, with handles
            lib.cylinder(0.017, HEIGHT, (x, door + side * 0.045, HEIGHT / 2), m["zinc"], segments=8)
            lib.box((0.2, 0.02, 0.035), (x - 0.08, door + side * 0.06, 1.05), m["zinc"], bevel=0)
        for z in (0.2, 0.9, 1.6, 2.3):
            at = (-0.05, side * 1.265, z)
            lib.cylinder(0.022, 0.14, at, m["dark"], segments=10)
            lib.box((0.02, 0.1, 0.075), (-0.052, side * 1.215, z), m["dark"], bevel=0.004)
            lib.box((0.34, 0.012, 0.06), (0.22, door + side * 0.026, z), m["dark"], bevel=0)
        lamp = lib.flat("tail_lamp", (0.8, 0.03, 0.02), 0.25, emit=(1, 0.05, 0.03), emit_strength=2)
        amber = lib.flat("side_lamp", (1.0, 0.5, 0.05), 0.25, emit=(1, 0.45, 0.03), emit_strength=2)
        lib.box((0.03, 0.34, 0.12), (-0.03, side * 0.98, -0.34), m["black"], bevel=0.01)
        lib.box((0.02, 0.15, 0.09), (-0.045, side * 1.06, -0.34), lamp, bevel=0.004)
        lib.box((0.02, 0.09, 0.09), (-0.045, side * 0.92, -0.34), amber, bevel=0.004)
        lib.box((0.02, 0.12, 0.045), (-0.05, side * 1.05, HEIGHT + 0.09), lamp, bevel=0.004)
    lib.box((0.09, 2.5, 0.16), (0, 0, HEIGHT + 0.08), m["zinc"], bevel=0.01)
    lib.box((0.07, 2.4, 0.08), (0, 0, -0.09), m["zinc"], bevel=0.008)
    lib.box((0.08, 2.3, 0.12), (0.03, 0, -0.62), m["zinc"], bevel=0.015)
    for y in (-0.7, 0.7):
        lib.box((0.1, 0.07, 0.42), (0.08, y, -0.38), m["dark"], bevel=0)
    lib.decal(0.52, 0.13, (-0.018, 0, -0.62), base.picture("plate_truck"), "-x")


def chassis(m):
    for y in (-0.42, 0.42):
        lib.box((8.1, 0.08, 0.24), (4.15, y, -0.28), m["dark"], bevel=0)
    for x in (0.4, 1.9, 3.2, 5.6):
        lib.box((0.08, 2.3, 0.1), (x, 0, -0.2), m["dark"], bevel=0)
    for y in (-1.06, 1.06):
        wheel(4.4, y, m, twin=True)
        wheel(7.35, y, m)
        side = 1 if y > 0 else -1
        for dx in (-0.56, 0.56):
            lib.box((0.03, 0.55, 0.42), (4.4 + dx, y - side * 0.12, -0.42), m["black"], bevel=0)
        lib.box((1.15, 0.55, 0.03), (4.4, y - side * 0.12, -0.2), m["black"], bevel=0.01)
        for z in (-0.36, -0.62):  # guard between the axles
            lib.box((2.1, 0.03, 0.1), (2.4, side * 1.2, z), m["zinc"], bevel=0.006)
    lib.cylinder(0.27, 0.9, (5.75, -0.86, -0.52), m["zinc"], axis="x", segments=24, bevel=0.03)
    lib.box((0.7, 0.45, 0.4), (5.7, 0.86, -0.5), m["black"], bevel=0.02)
    for y in (-1.06, 1.06):  # chocks
        lib.box((0.2, 0.22, 0.16), (3.8, y, YARD + 0.08), m["yellow"], bevel=0.03)


def cab(m):
    blue = lib.flat("cab_blue", (0.10, 0.23, 0.42), 0.28)
    glass = lib.flat("cab_glass", (0.05, 0.08, 0.10), 0.04)
    black, half = m["black"], 1.2
    nose = [(8.62, 0.42), (8.32, 1.62)]  # lower and upper edge of the windscreen
    outline = [(6.62, -0.45), (6.85, -0.45), (6.95, -0.2), (7.75, -0.2), (7.85, -0.45),
               (8.6, -0.45), (8.66, 0.3), *nose, (8.05, 1.82), (6.62, 1.9)]  # fmt: skip
    side_profile(outline, -half, half, blue, bevel=0.03)
    # Glass lies a little in front of the paint.
    (x0, z0), (x1, z1) = nose
    normal = (z1 - z0, x0 - x1)
    d = 0.012 / math.hypot(*normal)
    quad = [
        (x + normal[0] * d, y, z + normal[1] * d)
        for x, y, z in ((x0, -1.05, z0), (x0, 1.05, z0), (x1, 1.0, z1), (x1, -1.0, z1))
    ]
    lib.polygon(quad, glass)
    for y in (-0.55, 0.2):
        lib.beam((8.65, y, 0.46), (8.52, y + 0.42, 0.98), 0.018, black)
    for side in (-1, 1):
        y = side * (half + 0.034)
        window = [(7.25, y, 0.62), (8.3, y, 0.62), (8.12, y, 1.46), (7.25, y, 1.5)]
        lib.polygon(window if side < 0 else window[::-1], glass)
        for x in (7.17, 8.42):  # seams of the door
            lib.box((0.012, 0.006, 1.75), (x, side * (half + 0.031), 0.65), black, bevel=0)
        lib.box((0.16, 0.03, 0.035), (7.3, side * (half + 0.045), 0.42), black, bevel=0.006)
        # Mirrors on their arms.
        for z in (0.75, 1.4):
            lib.beam((8.32, side * half, z), (8.5, side * 1.45, z), 0.025, black)
        lib.box((0.09, 0.22, 0.42), (8.5, side * 1.47, 1.2), black, bevel=0.03, segments=2)
        lib.box((0.09, 0.22, 0.2), (8.5, side * 1.47, 0.82), black, bevel=0.03, segments=2)
        lib.box((0.42, 0.12, 0.04), (7.05, side * 1.13, -0.62), m["zinc"], bevel=0)  # step
        lamp = lib.flat("cab_lamp", (0.95, 0.96, 0.95), 0.1, emit=(1, 0.98, 0.92), emit_strength=2)
        lib.box((0.05, 0.42, 0.17), (8.66, side * 0.86, -0.2), black, bevel=0.02)
        lib.box((0.03, 0.2, 0.12), (8.69, side * 0.93, -0.2), lamp, bevel=0.015)
        amber = lib.flat("side_lamp", (1.0, 0.5, 0.05), 0.25, emit=(1, 0.45, 0.03), emit_strength=2)
        lib.box((0.03, 0.09, 0.1), (8.69, side * 0.74, -0.2), amber, bevel=0.01)
        lib.box((0.05, 0.12, 0.04), (8.1, side * 0.95, 1.85), amber, bevel=0.01)
    for k in range(5):
        lib.box((0.03, 1.4, 0.04), (8.675, 0, -0.02 + 0.065 * k), m["zinc"], bevel=0.008)
    lib.box((0.02, 1.5, 0.4), (8.655, 0, 0.1), black, bevel=0)
    lib.box((0.16, 2.44, 0.34), (8.66, 0, -0.5), m["grey"], bevel=0.05, segments=2)
    lib.decal(0.52, 0.13, (8.744, 0, -0.5), base.picture("plate_truck"), "+x")
    lib.box((0.3, 2.1, 0.03), (8.42, 0, 1.76), black, bevel=0.01, rot=(0, 0.35, 0))  # sun visor
    deflector = [(6.75, 1.86), (7.95, 1.82), (7.2, 2.4), (6.75, 2.55)]
    side_profile(deflector, -1.0, 1.0, blue, bevel=0.02)


def box_truck(m):
    """Origin at the rear edge of the bed, on the level of the hall's floor; the cab is at +x."""
    cargo_box(m)
    tail(m)
    chassis(m)
    cab(m)
    # Outer skins with the lettering of a company that does not exist.
    picture = base.picture("truck_side", rough=0.35)
    for side, facing in ((-1, "-y"), (1, "+y")):
        lib.decal(LENGTH - 0.1, HEIGHT, (LENGTH / 2, side * 1.243, HEIGHT / 2), picture, facing)
    for side in (-1, 1):
        for z in (0.0, HEIGHT + 0.02):
            lib.box((LENGTH, 0.05, 0.07), (LENGTH / 2, side * 1.235, z), m["zinc"], bevel=0.01)


def dock_door_open(m):
    """4 m of wall with an open roller door and a leveller; its lip lies on the bed of the truck.

    Origin on the inner wall face, +x into the hall, like dock_door of build_world.py. The bed
    of the truck begins at x = -0.62.
    """
    wall, clad = base.wall_paint(), base.wall_cladding()
    for s in (-1, 1):
        lib.box((0.18, 0.4, 2.8), (-0.09, s * 1.8, 2.6), wall, bevel=0)
        lib.box((0.18, 0.4, 1.2), (-0.09, s * 1.8, 0.6), base.wall_lower(), bevel=0)
        lib.box((0.07, 0.11, 3.1), (-0.015, s * 1.56, 1.55), m["dark"], bevel=0.008)
        for k in range(12):
            lib.box((0.012, 0.112, 0.13), (0.018, s * 1.56, 0.07 + k * 0.26), m["yellow"], bevel=0)
        lib.box((0.09, 0.2, 0.45), (0.035, s * 1.78, 0.32), m["rubber"], bevel=0.02)
    lib.box((0.3, 3.3, 0.34), (-0.05, 0, 3.17), m["dark"], bevel=0.02)
    for k in range(3):  # the end of the rolled-up curtain
        lib.box((0.05, 3.02, 0.1), (-0.06, 0, 2.95 - 0.105 * k), m["grey"], bevel=0.015)
    lib.box((0.07, 3.02, 0.05), (-0.06, 0, 2.665), m["rubber"], bevel=0.015)
    lib.box((0.18, 3.2, 0.66), (-0.09, 0, 3.67), clad, bevel=0)
    base.corrugated(4.0, 4.0, base.ROOF, -0.04, clad)
    lib.decal(0.55, 0.55, (0.105, 0, 3.6), base.picture("plate_dock"), "+x")
    lib.box((0.02, 0.6, 0.6), (0.092, 0, 3.6), m["dark"])
    go = lib.flat("lamp_green", (0.05, 0.7, 0.2), 0.3, emit=(0.1, 1.0, 0.3), emit_strength=3)
    lib.box((0.03, 0.16, 0.34), (0.0, 1.8, 1.83), m["black"], bevel=0.01)
    lib.cylinder(0.05, 0.05, (0.015, 1.8, 1.91), lib.flat("lamp_off", (0.25, 0.04, 0.03), 0.2),
                 axis="x", segments=16)  # fmt: skip
    lib.cylinder(0.05, 0.05, (0.015, 1.8, 1.76), go, axis="x", segments=16)

    # Leveller: a tread plate in the floor, and its lip on the bed of the truck.
    tread = lib.flat("tread_plate", (0.36, 0.38, 0.40), 0.42, 0.7)
    lib.box((1.98, 2.0, 0.004), (1.0, 0, 0.002), tread, bevel=0)
    lib.box((0.9, 1.9, 0.012), (-0.45, 0, 0.012), tread, bevel=0)
    lib.box((0.05, 2.0, 0.012), (0.0, 0, 0.004), m["dark"], bevel=0)
    for i in range(24):
        for j in range(12):
            at = (0.07 + 0.082 * i, -0.91 + 0.165 * j + (0.082 if i % 2 else 0), 0.0045)
            turn = 0.7 if (i + j) % 2 else -0.7
            lib.box((0.055, 0.012, 0.003), at, m["zinc"], bevel=0, rot=(0, 0, turn))
    hazard = base.picture("hazard")
    for y in (-0.95, 0.95):
        lib.decal(1.96, 0.1, (1.0, y, 0.0062), hazard, "+z")


def dock_door_numbered(m, number):
    """The closed door of build_world.py with another number: materials are cached by name."""
    lib.material("plate_dock", f"plate_dock_{number}", rough=0.7)
    base.dock_door(m, number)
    lib.box((0.02, 3.06, 3.1), (-0.1, 0, 1.55), m["dark"], bevel=0)  # nothing shows between slats


def dock_shelter(m):
    """Soft black pads on the outside of a dock door, which close the gap round a truck."""
    pad = lib.flat("shelter", (0.035, 0.035, 0.04), 0.85)
    for s in (-1, 1):
        lib.box((0.5, 0.3, 3.75), (-0.43, s * 1.45, 1.4), pad, bevel=0.03, segments=2)
        for z in (0.55, 1.25, 1.95):
            lib.box((0.504, 0.304, 0.02), (-0.43, s * 1.45, z), m["dark"], bevel=0)
        lib.box((0.012, 0.09, 2.3), (-0.175, s * 1.37, 1.3), m["yellow"], bevel=0)
        lib.box((0.2, 0.25, 0.5), (-0.3, s * 1.0, -0.4), m["rubber"], bevel=0.02)
    lib.box((0.5, 3.2, 0.55), (-0.43, 0, 3.0), pad, bevel=0.03, segments=2)
    lib.box((0.4, 3.1, 0.2), (-0.4, 0, -0.12), pad, bevel=0)


def dock_gate(m):
    """A safety gate across the open dock, 0.1 (x) x 3.1 x 1.1, with a plate at lidar height."""
    yellow = m["yellow"]
    for y in (-1.5, 1.5):
        lib.box((0.1, 0.1, 1.1), (0, y, 0.55), yellow, bevel=0.01)
        lib.box((0.1, 0.1, 0.02), (0, y, 0.01), m["dark"], bevel=0)
    lib.box((0.05, 2.9, 0.36), (0, 0, 0.22), yellow, bevel=0.008)
    for x, facing in ((-0.0262, "-x"), (0.0262, "+x")):
        lib.decal(2.88, 0.3, (x, 0, 0.22), base.picture("hazard"), facing)
    for z in (0.7, 1.04):
        lib.box((0.05, 2.9, 0.07), (0, 0, z), yellow, bevel=0.012)
    for y in (-0.72, 0.0, 0.72):
        lib.box((0.035, 0.04, 0.62), (0, y, 0.71), yellow, bevel=0)


def dock_yard(m):
    """The grounds, 1.2 m below the hall's floor. Origin at the middle of the east wall."""
    ground = lib.material("asphalt", "asphalt", rough=0.95, tile=4.0)
    grass = lib.material("grass", "grass", rough=1.0, tile=4.0)
    for x0, x1, y0, y1, z, mat in (
        (-90.0, 90.0, -90.0, 90.0, YARD - 0.1, grass),
        (-40.0, 23.0, -23.0, 21.0, YARD, ground),
    ):
        corners = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
        uvs = [(x / 4.0, y / 4.0) for x, y in corners]
        lib.polygon([(x, y, z) for x, y in corners], mat, uvs=uvs)
    paint = base.picture("marking_white")
    for y in (-12.1, -7.0, -1.0, 4.1):  # between the bays
        for k in range(5):
            lib.box((1.3, 0.12, 0.006), (2.0 + 2.1 * k, y, YARD + 0.003), paint, bevel=0)
    concrete = base.wall_paint()
    lib.box((0.2, 44.2, 0.24), (23.1, -1.0, YARD + 0.02), concrete, bevel=0.02)
    for y in (-23.1, 21.1):
        lib.box((63.2, 0.2, 0.24), (-8.4, y, YARD + 0.02), concrete, bevel=0.02)
    # The shadow of the truck in the first bay. The world casts none here, or the inside of the
    # truck would be dark.
    dark = lib.flat("yard_shadow", (0.12, 0.125, 0.13), 0.95)
    shadow = [(0.65, -0.85), (8.9, -0.85), (8.9, 1.65), (7.2, 2.9), (0.65, 2.9)]
    lib.polygon([(x, y - 10.0, YARD + 0.002) for x, y in shadow], dark)


def facade(m, width, doors=()):
    """The outside of a wall, facing +x: the sheets of the walls inside only have one side."""
    face = 0.24
    sheets = lib.flat("facade", (0.50, 0.55, 0.60), 0.5)
    trim = m["dark"]
    edges = [-width / 2, *(y + s * 1.45 for y in doors for s in (-1, 1)), width / 2]
    for y0, y1 in zip(edges[::2], edges[1::2], strict=True):
        base.corrugated(y1 - y0, 0.0, base.ROOF + 0.2, face, sheets, y=(y0 + y1) / 2)
    for y in doors:
        base.corrugated(2.9, 3.0, base.ROOF + 0.2, face, sheets, y=y)
    plinth = -YARD + 0.02
    lib.box((0.1, width, plinth), (face, 0, YARD + plinth / 2), base.wall_paint(), bevel=0)
    lib.box((0.14, width, 0.05), (face, 0, 0.03), trim, bevel=0)
    lib.box((0.5, width, 0.12), (0.1, 0, base.ROOF + 0.24), trim, bevel=0.01)
    for y in (-width / 2 + 0.08, width / 2 - 0.08):
        lib.box((0.12, 0.16, base.ROOF + 0.2), (face, y, base.ROOF / 2 + 0.1), trim, bevel=0)


def facade_docks(m):
    """The east side of the hall with its three docks."""
    facade(m, 28.4, doors=(-10.0, -4.0, 2.0))
    base.stencil("VR WAREHOUSE", 0.75, 4.55, 0.262, (0.0, 9.0), y=8.4, colour=(0.93, 0.94, 0.95))
    lamp = lib.flat("wall_lamp", (0.95, 0.95, 0.9), 0.2, emit=(1.0, 0.95, 0.85), emit_strength=2)
    for number, y in enumerate((-10.0, -4.0, 2.0), start=1):
        plate = base.picture("plate_dock" if number == 1 else f"plate_dock_{number}")
        lib.decal(0.8, 0.8, (0.27, y, 3.95), plate, "+x")
        lib.box((0.22, 0.5, 0.1), (0.35, y, 4.6), m["dark"], bevel=0.01)
        lib.box((0.18, 0.44, 0.012), (0.36, y, 4.545), lamp, bevel=0)


def facade_side(m):
    """The south side of the hall."""
    facade(m, 32.4)
