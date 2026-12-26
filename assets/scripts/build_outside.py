"""What stands outside the large warehouse: the driver's cab of the truck, facades, yard and sky.

Part of build_world_large.py. Nothing in the hall changes with it: the lidar only sees collision
boxes, and the outer walls close the view of the depth camera. Yard and grass are pale because the
light of the simulator is made for the hall; outside it has to pass for daylight.
"""

import math

import bpy  # isort: skip  (first, or the bpy package has no bmesh yet)
import bmesh
import build_world as base
import lib

YARD = -1.2  # height of the yard
HALF = 1.2  # of the cab's width
ARCH, AXLE = 0.6, 7.35  # radius of the wheel arch, and x of the front axle
NOSE = (8.72, 0.42), (8.36, 1.62)  # lower and upper edge of the windscreen


def rounded(x, y, z, front, top):
    """Pull a point of the cab in near its side edges: round corners in plan and along the roof."""
    r = 0.3
    d = max(0.0, (abs(y) - (HALF - r)) / r)
    drop = 1 - math.sqrt(max(0.0, 1 - min(d, 1.0) ** 2))
    if x > front:
        x -= r * drop * min(1.0, (x - front) / 0.25)
    if z > top:
        z -= 0.2 * drop * min(1.0, (z - top) / 0.2)
    return x, y, z


def stations(y0, y1, n=6):
    """Values from y0 to y1, close together near both ends."""
    middle, half = (y0 + y1) / 2, (y1 - y0) / 2
    return [middle - half * math.cos(math.pi * k / (2 * n)) for k in range(2 * n + 1)]


def loft(outline, y0, y1, mat, front=9.0, top=9.0, closed=True, lift=0.0):
    """Pull an (x, z) outline, counter-clockwise seen from -y, from y0 to y1 with rounded edges."""
    bm = bmesh.new()
    rows = []
    for y in stations(y0, y1):
        points = [rounded(x, y, z, front, top) for x, z in outline]
        rows.append([bm.verts.new((x + lift, y, z)) for x, y, z in points])
    n = len(outline)
    for a, b in zip(rows, rows[1:], strict=False):
        for i in range(n if closed else n - 1):
            j = (i + 1) % n
            bm.faces.new((a[i], b[i], b[j], a[j]))
    if closed:
        for row, turn in ((rows[0], 1), (rows[-1], -1)):
            bm.faces.new(row[::turn])
        bmesh.ops.triangulate(bm, faces=[f for f in bm.faces if len(f.verts) > 4])
    bm.normal_update()
    lib.box_uv(bm, bm.faces, mat.get("tile", 1.0))
    return lib.finish(bm, mat)


def arch(radius, z=YARD + 0.48, low=-0.45, steps=12):
    """The outline of the wheel arch, from back to front."""
    start = math.asin((low - z) / radius)
    turn = [math.pi - start - k * (math.pi - 2 * start) / steps for k in range(steps + 1)]
    return [(AXLE + radius * math.cos(a), z + radius * math.sin(a)) for a in turn]


def cab(m):
    blue = lib.flat("cab_blue", (0.13, 0.33, 0.62), 0.22)
    glass = lib.flat("cab_glass", (0.10, 0.14, 0.17), 0.04)
    seam = lib.flat("cab_seam", (0.03, 0.05, 0.09), 0.8)
    chrome = lib.flat("chrome", (0.78, 0.80, 0.82), 0.2, 0.6)
    black = m["black"]
    grey = lib.flat("cab_plastic", (0.24, 0.25, 0.27), 0.6)
    outline = [(6.62, -0.45), *arch(ARCH), (8.7, -0.45), (8.76, 0.1), (8.75, 0.34), *NOSE,
               (8.24, 1.79), (8.05, 1.87), (7.6, 1.92), (6.62, 1.94)]  # fmt: skip
    loft(outline, -HALF, HALF, blue, front=7.95, top=1.5)
    # Glass lies a little in front of the paint.
    steps = [k / 4 for k in range(5)]
    (x0, z0), (x1, z1) = NOSE
    screen = [(x0 + (x1 - x0) * k, z0 + 0.04 + (z1 - z0 - 0.06) * k) for k in steps]
    border = [(x0 + (x1 - x0) * k, z0 + 0.01 + (z1 - z0) * k) for k in steps]
    loft(border, -1.13, 1.13, black, front=7.95, closed=False, lift=0.008)
    loft(screen, -1.08, 1.08, glass, front=7.95, closed=False, lift=0.014)
    for y in (-0.62, 0.12):
        lib.beam((8.76, y, 0.46), (8.62, y + 0.5, 0.94), 0.016, black)
    for side in (-1, 1):
        cab_side(m, side, glass, seam, chrome, black, grey)
    # Grille: a dark opening with a bright frame, slats and a badge.
    lib.box((0.03, 1.3, 0.52), (8.758, 0, 0.09), black, bevel=0.0)
    for z in (-0.18, 0.36):
        lib.box((0.05, 1.36, 0.03), (8.765, 0, z), chrome, bevel=0.01)
    for y in (-0.67, 0.67):
        lib.box((0.05, 0.03, 0.56), (8.765, y, 0.09), chrome, bevel=0.01)
    for k in range(6):
        lib.box((0.03, 1.28, 0.028), (8.778, 0, -0.11 + 0.08 * k), grey, bevel=0.008)
    lib.cylinder(0.085, 0.03, (8.79, 0, 0.24), chrome, axis="x", segments=24, bevel=0.008)
    lib.cylinder(0.06, 0.036, (8.79, 0, 0.24), m["orange"], axis="x", segments=24)
    # Bumper with an air intake and the plate.
    bumper = [(8.5, -0.76), (8.8, -0.76), (8.85, -0.7), (8.85, -0.34), (8.81, -0.24), (8.5, -0.24)]
    loft(bumper, -HALF - 0.01, HALF + 0.01, grey, front=8.3)
    lib.box((0.02, 1.1, 0.12), (8.845, 0, -0.63), black, bevel=0)
    lib.decal(0.52, 0.13, (8.862, 0, -0.45), base.picture("plate_truck"), "+x")
    # Sun visor, wind deflector with a gap to the roof, marker lamps.
    lib.box((0.3, 2.0, 0.025), (8.47, 0, 1.80), black, bevel=0.01, rot=(0, 0.35, 0))
    deflector = [(6.75, 1.95), (8.0, 1.95), (7.92, 2.05), (7.7, 2.24), (7.4, 2.42), (7.05, 2.54),
                 (6.75, 2.58)]  # fmt: skip
    loft(deflector, -1.12, 1.12, blue, front=7.3, top=2.2)
    amber = lib.flat("side_lamp", (1.0, 0.5, 0.05), 0.25, emit=(1, 0.45, 0.03), emit_strength=2)
    for y in (-0.8, -0.27, 0.27, 0.8):
        lib.box((0.07, 0.11, 0.035), (8.12, y, 1.885), amber, bevel=0.012)
    lib.cylinder(0.05, 1.7, (6.52, 0.95, 0.75), chrome, segments=16)  # exhaust


def cab_side(m, side, glass, seam, chrome, black, grey):
    face = side * HALF

    def flat(points, mat, out):
        corners = [(x, face + side * out, z) for x, z in points]
        lib.polygon(corners if side < 0 else corners[::-1], mat)

    window = [(7.2, 0.62), (8.3, 0.62), (8.33, 0.72), (8.14, 1.42), (8.06, 1.5), (7.26, 1.52),
              (7.2, 1.46)]  # fmt: skip
    cx, cz = (sum(p[k] for p in window) / len(window) for k in (0, 1))
    frame = [(cx + (x - cx) * 1.07, cz + (z - cz) * 1.09) for x, z in window]
    flat(frame, black, 0.003)
    flat(window, glass, 0.006)
    lib.box((0.02, 0.008, 0.86), (8.02, face + side * 0.007, 1.05), black, bevel=0)
    # The gap round the door, which follows the wheel arch.
    door = [(7.08, 1.6), (7.08, 0.05), (7.3, -0.02), (7.62, -0.02), (7.98, -0.2), (8.08, -0.4),
            (8.46, -0.4), (8.46, 0.6), (8.2, 1.6), (7.08, 1.6)]  # fmt: skip
    for (x0, z0), (x1, z1) in zip(door, door[1:], strict=False):
        d = math.hypot(x1 - x0, z1 - z0) / 0.009
        ex, ez = (z1 - z0) / d, (x0 - x1) / d
        strip = [(x0 - ex, z0 - ez), (x1 - ex, z1 - ez), (x1 + ex, z1 + ez), (x0 + ex, z0 + ez)]
        flat(strip[::-1], seam, 0.002)
        flat(strip, seam, 0.002)
    lib.box((0.2, 0.01, 0.07), (7.26, face + side * 0.005, 0.42), black, bevel=0.0)
    lib.box((0.17, 0.03, 0.03), (7.26, face + side * 0.025, 0.43), grey, bevel=0.01)
    # A lip round the wheel arch, dark inside, and a step below the door.
    ring = arch(ARCH + 0.02)
    for (x0, z0), (x1, z1) in zip(ring, ring[1:], strict=False):
        lib.beam((x0, face, z0), (x1, face, z1), 0.05, grey, height=0.05)
    lib.box((0.5, 0.3, 0.05), (8.32, side * 1.03, -0.52), grey, bevel=0.012)
    lib.box((0.42, 0.24, 0.02), (8.32, side * 1.04, -0.488), chrome, bevel=0)
    # Mirrors on their arms.
    for z in (0.78, 1.42):
        lib.beam((8.24, side * 1.15, z), (8.52, side * 1.44, z), 0.025, black)
    for z, height in ((1.2, 0.46), (0.82, 0.22)):
        lib.box((0.12, 0.24, height), (8.54, side * 1.45, z), black, bevel=0.045, segments=3)
        lib.box((0.005, 0.18, height - 0.08), (8.479, side * 1.45, z), glass, bevel=0)
    # Head lamp: a dark housing with two round lamps, turn signal and a clear edge.
    lamp = lib.flat("cab_lamp", (0.95, 0.96, 0.95), 0.1, emit=(1, 0.98, 0.92), emit_strength=2)
    amber = lib.flat("side_lamp", (1.0, 0.5, 0.05), 0.25, emit=(1, 0.45, 0.03), emit_strength=2)
    lib.box((0.12, 0.36, 0.2), (8.72, side * 0.87, -0.1), black, bevel=0.03, segments=2)
    for y, radius in ((0.78, 0.075), (0.95, 0.06)):
        at = (8.782, side * y, -0.1)
        lib.cylinder(radius + 0.012, 0.012, at, chrome, axis="x", segments=24)
        lib.cylinder(radius, 0.02, at, lamp, axis="x", segments=24, bevel=0.006)
    lib.box((0.03, 0.3, 0.035), (8.77, side * 0.87, 0.03), amber, bevel=0.01)
    lib.cylinder(0.05, 0.03, (8.845, side * 0.74, -0.6), lamp, axis="x", segments=20)


# ---------------------------------------------------------------------------- grounds and sky


def ground(x0, x1, y0, y1, z, mat, tile=None):
    """A level piece of ground. Without `tile` it shows one whole picture."""
    corners = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    whole = [(0, 0), (1, 0), (1, 1), (0, 1)]
    uvs = [(x / tile, y / tile) for x, y in corners] if tile else whole
    lib.polygon([(x, y, z) for x, y in corners], mat, uvs=uvs)


def dock_yard(m):
    """The grounds, 1.2 m below the hall's floor. Origin at the middle of the east wall."""
    asphalt = lib.material("asphalt", "asphalt", rough=0.95, tile=4.0)
    ground(-150, 150, -150, 150, YARD - 0.1, lib.material("grass", "grass", rough=1.0), 6.0)
    ground(-40, 0.3, -23, 21, YARD, asphalt, 4.0)
    ground(0.3, 23.0, -23, 21, YARD, lib.material("yard", "yard", rough=0.9))
    kerb = lib.flat("kerb", (0.82, 0.82, 0.78), 0.9)
    lib.box((0.2, 44.2, 0.24), (23.1, -1.0, YARD + 0.02), kerb, bevel=0.02)
    for y in (-23.1, 21.1):
        lib.box((63.2, 0.2, 0.24), (-8.4, y, YARD + 0.02), kerb, bevel=0.02)
    # The base of the south wall stays when the overview camera hides that wall.
    lib.box((32.6, 0.16, 1.2), (-16.0, -14.3, YARD + 0.6), base.wall_paint(), bevel=0)
    lib.box((32.6, 0.18, 0.05), (-16.0, -14.3, 0.0), m["yellow"], bevel=0)
    # Shadows. The outside casts none, or the hall and the inside of the truck would be dark.
    shade = lib.material("asphalt_shade", "asphalt_shade", rough=1.0)
    hall = [(-16.2 - 16.2, 14.2), (0.2, 14.2), (-4.1, 17.3), (-20.5 - 16.2, 17.3),
            (-20.5 - 16.2, -11.1), (-16.2 - 16.2, -14.2)]  # fmt: skip
    truck = [(0.65, -10.85), (8.9, -10.85), (8.9, -8.35), (7.2, -7.1), (0.65, -7.1)]
    for outline in (hall, truck):
        points = [(x, y, YARD + 0.002) for x, y in outline]
        lib.polygon(points, shade, uvs=[(x / 4, y / 4) for x, y in outline])


def daylight_sky(m):
    """A dome with a painted sky that glows by itself, 110 m wide round the hall."""
    mat = lib.material("sky", color=(0, 0, 0), rough=1.0)
    tree = mat.node_tree
    node = tree.nodes.new("ShaderNodeTexImage")
    node.image = bpy.data.images.load(str(lib.TEXTURES / "sky.jpg"))
    shader = tree.nodes["Principled BSDF"]
    tree.links.new(node.outputs["Color"], shader.inputs["Emission Color"])
    shader.inputs["Emission Strength"].default_value = 1.0
    shader.inputs["Specular IOR Level"].default_value = 0.0
    around, up, radius = 48, 12, 110.0

    def point(i, j):
        a, b = math.tau * i / around, math.radians(-3 + 93 * j / up)
        return (radius * math.cos(b) * math.cos(a), radius * math.cos(b) * math.sin(a),
                radius * math.sin(b) + YARD)  # fmt: skip

    for i in range(around):
        for j in range(up):
            corners = [(i + 1, j), (i, j), (i, j + 1), (i + 1, j + 1)]
            if j == up - 1:
                corners = corners[:3]
            uvs = [(1 - a / around, b / up) for a, b in corners]
            lib.polygon([point(a, b) for a, b in corners], mat, uvs=uvs)


def facade(m, width, doors=()):
    """The outside of a wall, facing +x: the sheets of the walls inside only have one side."""
    face = 0.24
    sheets = lib.flat("facade", (0.74, 0.78, 0.82), 0.5)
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
    base.stencil("VR WAREHOUSE", 0.75, 4.55, 0.262, (0.0, 9.0), y=8.4, colour=(0.12, 0.25, 0.45))
    lamp = lib.flat("wall_lamp", (0.95, 0.95, 0.9), 0.2, emit=(1.0, 0.95, 0.85), emit_strength=2)
    for number, y in enumerate((-10.0, -4.0, 2.0), start=1):
        plate = base.picture("plate_dock" if number == 1 else f"plate_dock_{number}")
        lib.decal(0.8, 0.8, (0.27, y, 3.95), plate, "+x")
        lib.box((0.22, 0.5, 0.1), (0.35, y, 4.6), m["dark"], bevel=0.01)
        lib.box((0.18, 0.44, 0.012), (0.36, y, 4.545), lamp, bevel=0)


def facade_side(m):
    """The south side of the hall."""
    facade(m, 32.4)
