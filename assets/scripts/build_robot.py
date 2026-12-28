"""Generate the robot's visual meshes: build_robot.py [name ...]

Needs the bpy package or blender -b -P. Dimensions mirror rover_description/urdf.
Each mesh is authored in the frame of the link that shows it, the body in heights above the floor.
"""

import math
import sys
from pathlib import Path

import bpy  # isort: skip  (first, or the bpy package has no bmesh yet)
import bmesh
from mathutils import Vector

sys.path.insert(0, str(Path(__file__).parent))
import lib  # noqa: E402

AXLE, SCAN, PLATE = 0.075, 0.26, 0.335
LENGTH, WIDTH = 0.57, 0.46
LIDAR = ((0.235, 0.18), (-0.235, -0.18))
ARM_X = 0.205
MAST = (0.025, -0.18)
MAST_TOP = 1.10 - PLATE
HEAD = (0.085 - MAST[0], 0.0, 1.15 - PLATE)  # the camera's axis, from the foot of the mast
LENS = 0.027  # in front of that axis
CARGO_X, CARGO_LENGTH, CARGO_WIDTH, RIM, RIM_HEIGHT = -0.136, 0.238, 0.40, 0.012, 0.025


def mats():
    f = lib.flat
    return dict(
        shell=f("robot_shell", (0.90, 0.91, 0.92), 0.30, 0.0),
        accent=f("robot_accent", (0.95, 0.42, 0.05), 0.32, 0.0),
        deck=f("robot_deck", (0.12, 0.125, 0.14), 0.48, 0.3),
        joint=f("robot_joint", (0.15, 0.155, 0.17), 0.42, 0.4),
        rubber=f("robot_rubber", (0.055, 0.055, 0.06), 0.85),
        gloss=f("robot_gloss", (0.02, 0.022, 0.028), 0.07, 0.2),
        metal=f("robot_metal", (0.70, 0.72, 0.75), 0.32, 0.9),
        line=f("robot_line", (0.17, 0.18, 0.20), 0.65),
        led=f("robot_led", (0.1, 0.8, 1.0), 0.3, emit=(0.1, 0.75, 1.0), emit_strength=2.5),
        tail=f("robot_tail", (0.8, 0.05, 0.03), 0.2, emit=(1.0, 0.06, 0.03), emit_strength=1.2),
        screen=f("robot_screen", (0.03, 0.09, 0.14), 0.08, emit=(0.02, 0.16, 0.26)),
        red=f("robot_red", (0.85, 0.04, 0.03), 0.25),
        yellow=f("robot_yellow", (0.96, 0.76, 0.06), 0.40),
        copper=f("robot_copper", (0.86, 0.53, 0.3), 0.3, 1.0),
    )


def slab(length, width, radius, z0, z1, mat, bevel=0.0, taper=0.0, x=0.0, y=0.0, segments=3):
    outline = lib.rounded_rect(length, width, radius, 10, x, y)
    return lib.prism(outline, z0, z1, mat, bevel=bevel, taper=taper, segments=segments)


def loft(sections, mat, steps=6):
    """A body through rounded rectangles (z, half depth, half width, corner radius[, x])."""
    bm = bmesh.new()
    rings = []
    for z, hx, hy, r, *shift in sections:
        outline = lib.rounded_rect(2 * hx, 2 * hy, r, steps, shift[0] if shift else 0.0)
        rings.append([bm.verts.new((x, y, z)) for x, y in outline])
    n = len(rings[0])
    for a, b in zip(rings, rings[1:], strict=False):
        for i in range(n):
            bm.faces.new((a[i], a[(i + 1) % n], b[(i + 1) % n], b[i]))
    bm.faces.new(list(reversed(rings[0])))
    bm.faces.new(rings[-1])
    bm.normal_update()
    lib.box_uv(bm, bm.faces, 1.0)
    return lib.finish(bm, mat)


def hose(points, radius, mat, ring=8, fine=8):
    """A cable through 3D points (Catmull-Rom)."""
    p = [Vector(q) for q in (points[0], *points, points[-1])]
    line = []
    for a, b, c, d in zip(p, p[1:], p[2:], p[3:], strict=False):
        for k in range(fine):
            t = k / fine
            line.append(
                0.5
                * (
                    2 * b
                    + (c - a) * t
                    + (2 * a - 5 * b + 4 * c - d) * t**2
                    + (3 * b - a - 3 * c + d) * t**3
                )
            )
    line.append(p[-1])
    bm = bmesh.new()
    rings, side = [], None
    for i, q in enumerate(line):
        ahead = (line[min(i + 1, len(line) - 1)] - line[max(i - 1, 0)]).normalized()
        if side is None:
            side = ahead.orthogonal().normalized()
        side = (side - ahead * side.dot(ahead)).normalized()
        up = ahead.cross(side)
        rings.append(
            [
                bm.verts.new(q + radius * (math.cos(a) * side + math.sin(a) * up))
                for a in (math.tau * k / ring for k in range(ring))
            ]
        )
    for a, b in zip(rings, rings[1:], strict=False):
        for k in range(ring):
            bm.faces.new((a[k], a[(k + 1) % ring], b[(k + 1) % ring], b[k]))
    bm.faces.new(list(reversed(rings[0])))
    bm.faces.new(rings[-1])
    bm.normal_update()
    lib.box_uv(bm, bm.faces, 1.0)
    return lib.finish(bm, mat)


def cut(obj, *tools):
    """Take the tools away from obj."""
    for tool in tools:
        change = obj.modifiers.new("cut", "BOOLEAN")
        change.operation, change.solver, change.object = "DIFFERENCE", "EXACT", tool
        bpy.context.view_layer.objects.active = obj
        bpy.ops.object.modifier_apply(modifier=change.name)
    obj.data.set_sharp_from_angle(angle=math.radians(40))
    return obj


def arch(side, r0, r1, y0, y1, mat, low=0.052):
    """A ring segment over the wheel, from the height `low` on one side to the other."""
    bm = bmesh.new()
    start = math.asin((low - AXLE) / r1)
    rings = []
    for i in range(29):
        a = start + (math.pi - 2 * start) * i / 28
        c, s = math.cos(a), math.sin(a)
        rings.append(
            [
                bm.verts.new((r * c, side * y, AXLE + r * s))
                for r, y in ((r0, y0), (r1, y0), (r1, y1), (r0, y1))
            ]
        )
    for a, b in zip(rings, rings[1:], strict=False):
        for k in range(4):
            bm.faces.new((a[k], a[(k + 1) % 4], b[(k + 1) % 4], b[k]))
    bm.faces.new(rings[0])
    bm.faces.new(list(reversed(rings[-1])))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    lib.box_uv(bm, bm.faces, 1.0)
    return lib.finish(bm, mat)


def stop_button(m, x, y, z):
    lib.cylinder(0.021, 0.005, (x, y, z + 0.0025), m["yellow"], segments=32, bevel=0.0015)
    lib.cylinder(0.010, 0.010, (x, y, z + 0.010), m["metal"], segments=20)
    lib.cylinder(0.016, 0.010, (x, y, z + 0.019), m["red"], segments=32, bevel=0.004)


def body(m):
    # Lower half: bumper all round, painted shell with the wheels inside its outline.
    well = [
        lib.cylinder(0.084, 0.075, (0, s * 0.2135, AXLE), m["line"], axis="y", segments=56)
        for s in (-1, 1)
    ]
    foot = [lib.box((0.168, 0.075, 0.08), (0, s * 0.2135, 0.035), m["line"], 0) for s in (-1, 1)]
    slab(0.50, 0.342, 0.05, 0.042, 0.060, m["deck"], x=0)
    cut(slab(LENGTH, WIDTH, 0.075, 0.050, 0.102, m["rubber"], bevel=0.010), *well, *foot)
    cut(slab(0.556, 0.446, 0.070, 0.100, 0.106, m["line"]), *well)
    cut(slab(0.564, 0.454, 0.072, 0.105, 0.222, m["shell"], bevel=0.012, taper=0.002), *well)
    for tool in (*well, *foot):
        bpy.data.objects.remove(tool)
    slab(0.546, 0.436, 0.066, 0.2215, 0.2255, m["deck"], bevel=0.001)
    for s in (-1, 1):
        lib.box((0.170, 0.004, 0.108), (0, s * 0.174, 0.106), m["line"], bevel=0)
        arch(s, 0.0832, 0.094, 0.214, 0.2285, m["accent"], low=0.106)
        for x in (-0.175, 0.175):  # service panels with vents behind, a handle in front
            lib.box((0.110, 0.0015, 0.074), (x, s * 0.2262, 0.163), m["line"], bevel=0)
            lib.box((0.107, 0.0020, 0.071), (x, s * 0.2264, 0.163), m["shell"], bevel=0)
        for k in range(5):
            lib.box((0.052, 0.0012, 0.0042), (-0.175, s * 0.2275, 0.145 + k * 0.009), m["line"], 0)
        lib.box((0.050, 0.0016, 0.012), (0.175, s * 0.2272, 0.163), m["accent"], bevel=0.0005)
        for x in (-0.222, -0.128, 0.128, 0.222):
            for z in (0.134, 0.192):
                lib.cylinder(0.0026, 0.002, (x, s * 0.2268, z), m["metal"], axis="y", segments=10)

    # Front: a dark band with the two headlamps (own links) at its ends, an orange nose line.
    lib.box((0.0040, 0.330, 0.036), (0.2803, 0, 0.168), m["gloss"], bevel=0.0012, segments=2)
    lib.box((0.0030, 0.330, 0.0040), (0.2808, 0, 0.1445), m["accent"], bevel=0)
    # Rear: tail lights, charging contacts, service socket.
    lib.box((0.0040, 0.330, 0.036), (-0.2803, 0, 0.168), m["gloss"], bevel=0.0012, segments=2)
    for s in (-1, 1):
        lib.box((0.0030, 0.050, 0.010), (-0.2820, s * 0.130, 0.168), m["tail"], bevel=0.0008)
        lib.box((0.0030, 0.040, 0.016), (-0.2822, s * 0.030, 0.168), m["copper"], bevel=0.0008)
    lib.cylinder(0.011, 0.004, (-0.2812, 0.085, 0.168), m["metal"], axis="x", segments=24)
    lib.cylinder(0.007, 0.0045, (-0.2814, 0.085, 0.168), m["rubber"], axis="x", segments=20)

    # The slot: a narrow core carries the upper half, the lidars look out at two corners.
    slab(0.40, 0.29, 0.020, 0.224, 0.296, m["line"])
    for x, y in LIDAR:
        lib.cylinder(0.044, 0.003, (x, y, 0.2265), m["metal"], segments=40, bevel=0.001)
        lib.cylinder(0.044, 0.003, (x, y, 0.2940), m["deck"], segments=40, bevel=0.001)

    # Upper half: white frame, dark plate.
    slab(0.564, 0.454, 0.072, 0.295, 0.327, m["shell"], bevel=0.007, segments=3)
    slab(0.550, 0.440, 0.066, 0.326, PLATE, m["deck"], bevel=0.0025)
    for s in (-1, 1):  # a dark groove behind the status lamps
        lib.box((0.425, 0.0024, 0.0135), (0, s * 0.2262, 0.310), m["gloss"], bevel=0)
    lib.box((0.0024, 0.315, 0.0135), (-0.2812, 0, 0.310), m["gloss"], bevel=0)

    # Cargo deck: low rim with orange corners, ribbed mat, one field per box.
    x0, x1 = CARGO_X - CARGO_LENGTH / 2, CARGO_X + CARGO_LENGTH / 2
    top = PLATE + RIM_HEIGHT
    outer = slab(
        CARGO_LENGTH + 2 * RIM,
        CARGO_WIDTH + 2 * RIM,
        0.020,
        PLATE - 0.002,
        top,
        m["shell"],
        bevel=0.003,
        x=CARGO_X,
    )
    inner = slab(CARGO_LENGTH, CARGO_WIDTH, 0.010, PLATE - 0.02, top + 0.02, m["line"], x=CARGO_X)
    cut(outer, inner)
    bpy.data.objects.remove(inner)
    for x in (x0, x1):
        for s in (-1, 1):
            corner = slab(
                0.046,
                0.046,
                0.0165,
                PLATE - 0.001,
                top + 0.0012,
                m["accent"],
                bevel=0.002,
                x=x + (RIM - 0.0215) * (1 if x > CARGO_X else -1),
                y=s * (CARGO_WIDTH / 2 + RIM - 0.0215),
            )
            # A little smaller than the deck, so that the corner also covers the inside of the rim.
            hollow = slab(
                CARGO_LENGTH - 0.0024,
                CARGO_WIDTH - 0.0024,
                0.0088,
                PLATE - 0.02,
                top + 0.02,
                m["line"],
                x=CARGO_X,
            )
            cut(corner, hollow)
            bpy.data.objects.remove(hollow)
    slab(
        CARGO_LENGTH - 0.002,
        CARGO_WIDTH - 0.002,
        0.009,
        PLATE - 0.001,
        PLATE + 0.0012,
        m["rubber"],
        x=CARGO_X,
    )
    for k in range(25):
        y = -0.186 + k * 0.0155
        lib.box((CARGO_LENGTH - 0.016, 0.0055, 0.0010), (CARGO_X, y, PLATE + 0.0016), m["deck"], 0)

    # In front of the deck: stop buttons and cable glands.
    stop_button(m, 0.222, 0.172, PLATE)
    stop_button(m, 0.060, 0.182, PLATE)
    for x, y in ((0.262, 0.120), (0.262, -0.120), (0.120, 0.195), (0.120, -0.205)):
        lib.cylinder(0.0050, 0.002, (x, y, PLATE + 0.0008), m["metal"], segments=12)
    lib.cylinder(0.012, 0.010, (0.100, 0.050, PLATE + 0.005), m["joint"], segments=6, bevel=0.0015)
    lib.cylinder(0.009, 0.016, (0.100, 0.050, PLATE + 0.012), m["rubber"], segments=20, bevel=0.002)
    hose(
        [
            (0.100, 0.050, PLATE + 0.012),
            (0.100, 0.049, PLATE + 0.034),
            (0.116, 0.038, PLATE + 0.042),
            (0.138, 0.022, PLATE + 0.030),
            (0.152, 0.012, PLATE + 0.020),
        ],
        0.0052,
        m["rubber"],
    )
    for obj in bpy.context.scene.collection.objects:
        obj.location.z -= AXLE


def wheel(m):
    lib.cylinder(0.0750, 0.036, (0, 0, 0), m["rubber"], axis="y", segments=64, bevel=0.004)
    for side in (-1, 1):
        lib.cylinder(
            0.057, 0.003, (0, side * 0.0178, 0), m["metal"], axis="y", segments=48, bevel=0.0008
        )
        lib.cylinder(0.050, 0.002, (0, side * 0.0190, 0), m["deck"], axis="y", segments=40)
        for k in range(6):
            a = math.tau * k / 6
            lib.box(
                (0.034, 0.0022, 0.011),
                (0.032 * math.cos(a), side * 0.0200, 0.032 * math.sin(a)),
                m["metal"],
                bevel=0.0008,
                rot=(0, -a, 0),
            )
        lib.cylinder(
            0.016, 0.004, (0, side * 0.0200, 0), m["accent"], axis="y", segments=28, bevel=0.001
        )


def caster(m):
    lib.cylinder(0.030, 0.020, (0, 0, 0), m["rubber"], axis="y", segments=36, bevel=0.003)
    lib.cylinder(0.017, 0.022, (0, 0, 0), m["metal"], axis="y", segments=24)
    for s in (-1, 1):
        lib.box((0.020, 0.003, 0.036), (0, s * 0.0135, 0.013), m["metal"], bevel=0.0008)
    lib.box((0.034, 0.032, 0.004), (0, 0, 0.031), m["metal"], bevel=0.0008)


def lidar(m):
    lib.cylinder(0.040, 0.018, (0, 0, -0.024), m["joint"], segments=48, bevel=0.002)
    lib.cylinder(0.0405, 0.003, (0, 0, -0.0135), m["accent"], segments=48)
    lib.cylinder(0.036, 0.026, (0, 0, 0.001), m["gloss"], segments=48)
    lib.cylinder(0.040, 0.017, (0, 0, 0.0225), m["joint"], segments=48, bevel=0.004)


def mast(m):
    # Foot with ribs, a light profile with dark grooves, the cable down its back.
    slab(0.074, 0.062, 0.010, 0.0, 0.008, m["joint"], bevel=0.002)
    for sx in (-1, 1):
        for sy in (-1, 1):
            lib.cylinder(0.0042, 0.004, (sx * 0.030, sy * 0.024, 0.009), m["metal"], segments=6)
    slab(0.058, 0.048, 0.010, 0.008, 0.050, m["joint"], bevel=0.003)
    loft([(0.040, 0.025, 0.020, 0.007), (MAST_TOP, 0.025, 0.020, 0.007)], m["shell"])
    for s in (-1, 1):
        lib.box((0.010, 0.001, MAST_TOP - 0.09), (0, s * 0.0201, MAST_TOP / 2 + 0.01), m["line"], 0)
    lib.box((0.0010, 0.014, MAST_TOP - 0.09), (0.0252, 0, MAST_TOP / 2 + 0.01), m["line"], bevel=0)
    slab(0.054, 0.044, 0.008, MAST_TOP * 0.62, MAST_TOP * 0.62 + 0.012, m["accent"])
    slab(0.054, 0.044, 0.008, MAST_TOP - 0.006, MAST_TOP + 0.006, m["joint"], bevel=0.002)
    # Status lamp of the robot, visible from everywhere.
    lib.cylinder(0.017, 0.012, (0, 0, MAST_TOP + 0.012), m["joint"], segments=32)
    lib.cylinder(0.0165, 0.030, (0, 0, MAST_TOP + 0.033), m["led"], segments=32)
    lib.cylinder(0.0175, 0.007, (0, 0, MAST_TOP + 0.051), m["joint"], segments=32, bevel=0.002)
    # Bracket and motor of the camera head, on its inner side.
    lib.box((0.062, 0.030, 0.022), (0.043, 0.008, MAST_TOP - 0.026), m["joint"], bevel=0.003)
    lib.box((0.032, 0.066, 0.014), (0.058, 0.034, MAST_TOP - 0.026), m["joint"], bevel=0.003)
    lib.box((0.032, 0.008, 0.104), (0.058, 0.063, MAST_TOP + 0.018), m["joint"], bevel=0.003)
    lib.cylinder(
        0.022, 0.030, (HEAD[0], 0.074, HEAD[2]), m["joint"], axis="y", segments=40, bevel=0.002
    )
    lib.cylinder(0.0225, 0.004, (HEAD[0], 0.080, HEAD[2]), m["accent"], axis="y", segments=40)
    lib.cylinder(0.009, 0.014, (HEAD[0], 0.054, HEAD[2]), m["metal"], axis="y", segments=24)
    # Display for the operator, on the back.
    lib.box((0.010, 0.040, 0.064), (-0.030, 0, 0.470), m["joint"], bevel=0.002)
    lib.box((0.0012, 0.033, 0.050), (-0.0353, 0, 0.472), m["screen"], bevel=0)
    for i, w in enumerate((0.022, 0.015, 0.019)):
        lib.box((0.0008, w, 0.003), (-0.0361, 0, 0.486 - i * 0.012), m["led"], bevel=0)
    hose(
        [
            (-0.050, 0.006, 0.0),
            (-0.049, 0.006, 0.030),
            (-0.033, 0.006, 0.075),
            (-0.031, 0.006, 0.20),
            (-0.031, 0.006, 0.40),
            (-0.031, 0.006, 0.62),
            (-0.031, 0.006, MAST_TOP - 0.120),
            (-0.026, 0.030, MAST_TOP - 0.060),
            (0.006, 0.050, MAST_TOP - 0.030),
            (0.034, 0.076, MAST_TOP + 0.010),
            (HEAD[0] - 0.004, 0.078, HEAD[2] - 0.016),
        ],
        0.0046,
        m["rubber"],
    )
    for z in (0.13, 0.32, 0.56):
        lib.box((0.013, 0.018, 0.008), (-0.030, 0.006, z), m["joint"], bevel=0.0012)


def camera(m):
    # The lenses sit at the origin and look along x.
    lib.box((0.046, 0.096, 0.044), (-0.027, 0, 0), m["shell"], bevel=0.010, segments=4)
    lib.box((0.006, 0.086, 0.032), (-0.0045, 0, 0), m["gloss"], bevel=0.0018, segments=2)
    lib.box((0.0085, 0.092, 0.040), (-0.0095, 0, 0), m["joint"], bevel=0.003, segments=2)
    for y, r in ((-0.030, 0.0095), (0.0, 0.0115), (0.030, 0.0095)):
        lib.cylinder(r + 0.0022, 0.003, (-0.0012, y, 0), m["joint"], axis="x", segments=28)
        lib.cylinder(r, 0.002, (0.0004, y, 0), m["gloss"], axis="x", segments=28, bevel=0.0006)
    lib.cylinder(0.0020, 0.001, (-0.0012, 0.0155, 0.010), m["led"], axis="x", segments=10)
    lib.box((0.026, 0.097, 0.0040), (-0.030, 0, 0.0), m["accent"], bevel=0)
    for k in range(5):  # cooling fins on the back
        lib.box((0.006, 0.060, 0.0022), (-0.0515, 0, -0.012 + k * 0.006), m["joint"], bevel=0)
    lib.cylinder(0.013, 0.003, (-LENS, 0.0485, 0), m["metal"], axis="y", segments=28)
    lib.cylinder(0.012, 0.003, (-LENS, -0.0485, 0), m["joint"], axis="y", segments=28)
    for obj in bpy.context.scene.collection.objects:  # turned about the axis of the head
        obj.location.x += LENS


def wrist_camera(m):
    # x looks out of the hand; z points away from the middle of the hand.
    lib.box((0.026, 0.060, 0.024), (-0.014, 0, 0), m["joint"], bevel=0.005, segments=3)
    lib.box((0.002, 0.050, 0.017), (-0.0008, 0, 0), m["gloss"], bevel=0.0006)
    for y, r in ((-0.016, 0.0050), (0.016, 0.0050), (0.0, 0.0068)):
        lib.cylinder(r, 0.0016, (0.0004, y, 0), m["gloss"], axis="x", segments=20, bevel=0.0004)
    lib.box((0.010, 0.0605, 0.0030), (-0.016, 0, 0), m["accent"], bevel=0)


def wrist_bracket(m):
    """From the flange above the hand to the wrist camera, in the frame of the tool."""
    lib.cylinder(0.0275, 0.005, (0, 0, -0.0010), m["joint"], segments=40, bevel=0.0008)
    lib.box((0.060, 0.026, 0.005), (0.047, 0, -0.0010), m["joint"], bevel=0.0010)
    for s in (-1, 1):
        lib.cylinder(0.0024, 0.002, (0.036, s * 0.008, 0.0022), m["metal"], segments=8)
        lib.cylinder(0.0024, 0.002, (0.036, s * 0.008, -0.0042), m["metal"], segments=8)
    hose(
        [(0.070, 0.0, -0.002), (0.062, 0.0, -0.018), (0.042, 0.0, -0.024), (0.024, 0.0, -0.020)],
        0.0026,
        m["rubber"],
    )


def barrel(m, radius, length, cap=0.72):
    """A joint across the arm: dark housing, orange covers with a metal ring and bolts."""
    lib.cylinder(radius, length, (0, 0, 0), m["joint"], axis="y", segments=56, bevel=radius * 0.10)
    for s in (-1, 1):
        y = s * length / 2
        lib.cylinder(radius * (cap + 0.10), 0.004, (0, y, 0), m["metal"], axis="y", segments=48)
        lib.cylinder(
            radius * cap, 0.010, (0, y, 0), m["accent"], axis="y", segments=48, bevel=0.0018
        )
        for k in range(6):
            a = math.tau * k / 6 + 0.26
            lib.cylinder(
                radius * 0.055,
                0.0012,
                (
                    radius * cap * 0.74 * math.cos(a),
                    y + s * 0.0052,
                    radius * cap * 0.74 * math.sin(a),
                ),
                m["joint"],
                axis="y",
                segments=8,
            )


def arm_base(m):
    lib.cylinder(0.064, 0.007, (0, 0, -0.0015), m["metal"], segments=56, bevel=0.0015)
    for k in range(8):
        a = math.tau * (k + 0.5) / 8
        lib.cylinder(
            0.0042,
            0.004,
            (0.0565 * math.cos(a), 0.0565 * math.sin(a), 0.003),
            m["joint"],
            segments=6,
        )
    lib.cylinder(0.050, 0.010, (0, 0, 0.004), m["joint"], segments=48, bevel=0.002)
    lib.box((0.026, 0.026, 0.020), (-0.050, 0.004, 0.008), m["joint"], bevel=0.003)


def arm_shoulder(m):
    lib.cylinder(0.0475, 0.003, (0, 0, 0.0110), m["accent"], segments=48)
    loft(
        [
            (0.012, 0.047, 0.047, 0.0465),
            (0.030, 0.047, 0.047, 0.0465),
            (0.046, 0.044, 0.044, 0.040),
            (0.060, 0.040, 0.038, 0.030),
            (0.085, 0.036, 0.036, 0.026),
        ],
        m["shell"],
        steps=10,
    )


def arm_upper(m):
    barrel(m, 0.046, 0.094)
    loft(
        [
            (0.030, 0.033, 0.037, 0.018),
            (0.050, 0.034, 0.038, 0.020),
            (0.120, 0.0315, 0.034, 0.020),
            (0.300, 0.0305, 0.030, 0.020),
            (0.345, 0.0290, 0.030, 0.018),
        ],
        m["shell"],
    )
    for s in (-1, 1):  # dark inlays
        lib.box(
            (0.022, 0.0030, 0.150),
            (0.004, s * 0.0325, 0.195),
            m["joint"],
            bevel=0.001,
            rot=(s * 0.022, 0, 0),
        )
    loft([(0.292, 0.0315, 0.0312, 0.020), (0.304, 0.0313, 0.0310, 0.020)], m["accent"])
    for z in (0.11, 0.2736):
        lib.box((0.015, 0.017, 0.010), (-0.036, 0, z), m["joint"], bevel=0.0012)


def arm_forearm(m):
    barrel(m, 0.040, 0.082)
    loft(
        [
            (0.026, 0.0290, 0.032, 0.016),
            (0.045, 0.0295, 0.032, 0.020),
            (0.110, 0.0290, 0.029, 0.0285),
            (0.178, 0.0285, 0.0285, 0.0280),
        ],
        m["shell"],
        steps=8,
    )
    lib.cylinder(0.0300, 0.010, (0, 0, 0.182), m["joint"], segments=40, bevel=0.001)
    lib.box((0.015, 0.017, 0.010), (-0.033, 0, 0.125), m["joint"], bevel=0.0012)


def arm_roll(m):
    lib.cylinder(0.0290, 0.012, (0, 0, 0.006), m["accent"], segments=40, bevel=0.0012)
    loft(
        [
            (0.010, 0.0275, 0.0275, 0.0270),
            (0.090, 0.0250, 0.0250, 0.0245),
            (0.150, 0.0225, 0.0245, 0.0180),
        ],
        m["shell"],
        steps=8,
    )
    lib.cylinder(0.0262, 0.006, (0, 0, 0.080), m["joint"], segments=40)
    lib.box((0.015, 0.017, 0.010), (-0.029, 0, 0.06), m["joint"], bevel=0.0012)


def arm_wrist(m):
    barrel(m, 0.030, 0.062)
    loft([(0.018, 0.0220, 0.0240, 0.012), (0.050, 0.0215, 0.0215, 0.0210)], m["shell"], steps=8)
    lib.cylinder(0.0240, 0.008, (0, 0, 0.054), m["joint"], segments=36, bevel=0.001)


PARTS = {
    "body": body,
    "wheel": wheel,
    "caster": caster,
    "lidar": lidar,
    "mast": mast,
    "camera": camera,
    "wrist_camera": wrist_camera,
    "wrist_bracket": wrist_bracket,
    "arm_base": arm_base,
    "arm_shoulder": arm_shoulder,
    "arm_upper": arm_upper,
    "arm_forearm": arm_forearm,
    "arm_roll": arm_roll,
    "arm_wrist": arm_wrist,
}


def main():
    wanted = [a for a in sys.argv[1:] if a in PARTS] or list(PARTS)
    for name in wanted:
        lib.reset()
        PARTS[name](mats())
        lib.export(name, directory=lib.ROBOT_MESHES, embed=True)
        corners = [v.co for v in bpy.context.view_layer.objects.active.data.vertices]
        low, high = ([f(c[i] for c in corners) for i in range(3)] for f in (min, max))
        print("BOUNDS", name, [round(v, 4) for v in low], [round(v, 4) for v in high])
        if name == "body":
            half = (max(high[0], -low[0]), max(high[1], -low[1]))
            assert (
                half[0] < LENGTH / 2 + 1e-4 and half[1] < WIDTH / 2 + 1e-4
            ), "outside the footprint"
            blocked = [
                c
                for c in corners
                if abs(c[2] + AXLE - SCAN) < 0.02 and (abs(c[0]) > 0.20 or abs(c[1]) > 0.145)
            ]
            assert not blocked, "the body reaches into the plane of the lidars"


if __name__ == "__main__":
    main()
