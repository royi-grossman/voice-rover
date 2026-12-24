"""Generate the robot's visual meshes: blender -b -P build_robot.py

Dimensions mirror rover_description/urdf. Each mesh is authored in the frame of the link that
shows it, so the xacro needs no visual origin:
  rover_body   base_link (wheel axle, 0.075 above the floor)
  rover_wheel  left/right_wheel_link (axis y)
  rover_caster front/rear_caster_link
  rover_lidar  lidar_link (the scan plane, 0.26 above the floor)
  rover_camera camera_link (x forward, the sensor sits at the origin)

Sight lines: nothing reaches the lidar's scan plane (all below 0.256 above the floor), and the body
stays behind x = 0.261, the camera sits at x = 0.262.
"""

import math
import sys
from pathlib import Path

import bmesh
import bpy

sys.path.insert(0, str(Path(__file__).parent))
import lib  # noqa: E402

AXLE = 0.075
SCAN = 0.26


def mats():
    f = lib.flat
    return dict(
        shell=f("rv_shell", (0.91, 0.92, 0.93), 0.24, 0.05),
        accent=f("rv_accent", (0.95, 0.42, 0.05), 0.28, 0.15),
        deck=f("rv_deck", (0.13, 0.14, 0.16), 0.42, 0.55),
        rubber=f("rv_rubber", (0.055, 0.055, 0.06), 0.85),
        gloss=f("rv_gloss", (0.02, 0.022, 0.028), 0.06, 0.2),
        metal=f("rv_metal", (0.72, 0.74, 0.77), 0.28, 1.0),
        line=f("rv_line", (0.20, 0.21, 0.23), 0.6),
        led=f("rv_led", (0.1, 0.8, 1.0), 0.3, emit=(0.1, 0.75, 1.0), emit_strength=3.0),
        head=f("rv_head", (0.95, 0.97, 1.0), 0.2, emit=(0.9, 0.95, 1.0), emit_strength=2.0),
        tail=f("rv_tail", (0.8, 0.05, 0.03), 0.2, emit=(1.0, 0.06, 0.03), emit_strength=1.5),
        ok=f("rv_ok", (0.1, 0.9, 0.35), 0.3, emit=(0.1, 1.0, 0.35), emit_strength=3.0),
        screen=f("rv_screen", (0.03, 0.09, 0.14), 0.08, emit=(0.02, 0.16, 0.26), emit_strength=1.0),
        red=f("rv_red", (0.85, 0.04, 0.03), 0.22),
        yellow=f("rv_yellow", (0.96, 0.76, 0.06), 0.35),
        copper=f("rv_copper", (0.86, 0.53, 0.3), 0.3, 1.0),
    )


def slab(length, width, radius, z0, z1, mat, bevel=0.0, taper=0.0, segments=3):
    return lib.prism(
        lib.rounded_rect(length, width, radius, 8),
        z0,
        z1,
        mat,
        bevel=bevel,
        taper=taper,
        segments=segments,
    )


def fender(side, mat):
    """An arch over the wheel, from the body side out to just past the tyre."""
    bm = bmesh.new()
    steps = 16
    rings = []
    for i in range(steps + 1):
        a = math.radians(12 + 156 * i / steps)
        c, s = math.cos(a), math.sin(a)
        rings.append(
            [
                bm.verts.new((r * c, side * y, AXLE + r * s))
                for r, y in ((0.081, 0.176), (0.095, 0.176), (0.093, 0.228), (0.083, 0.230))
            ]
        )
    for a, b in zip(rings, rings[1:], strict=False):
        for k in range(4):
            bm.faces.new((a[k], a[(k + 1) % 4], b[(k + 1) % 4], b[k]))
    bm.faces.new(rings[0])
    bm.faces.new(list(reversed(rings[-1])))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    lib.box_uv(bm, bm.faces, 1.0)
    lib.finish(bm, mat)


def body(m):
    slab(0.508, 0.364, 0.095, 0.045, 0.080, m["rubber"], bevel=0.008)  # bumper skirt
    slab(0.492, 0.352, 0.090, 0.078, 0.090, m["line"])  # shadow gap
    slab(0.500, 0.360, 0.095, 0.088, 0.155, m["shell"], bevel=0.016, taper=0.003)
    slab(0.474, 0.334, 0.082, 0.153, 0.166, m["led"])  # light strip
    slab(0.492, 0.352, 0.090, 0.164, 0.185, m["deck"], bevel=0.009)
    for side in (-1, 1):
        y = side * 0.1803
        lib.box((0.18, 0.004, 0.096), (0, side * 0.1795, 0.097), m["deck"], bevel=0.001)
        fender(side, m["accent"])
        for x in (-0.122, 0.122):  # accent panels
            lib.box((0.052, 0.004, 0.040), (x, y, 0.120), m["accent"], bevel=0.0015)
        for x in (-0.156, 0.156):  # panel lines
            lib.box((0.0018, 0.003, 0.060), (x, side * 0.1797, 0.121), m["line"], bevel=0)
        for k in range(3):  # vents
            lib.box(
                (0.034, 0.003, 0.004), (-0.122, side * 0.1825, 0.108 + k * 0.01), m["line"], bevel=0
            )
    # Front: sensor visor and head lights.
    lib.box((0.008, 0.170, 0.040), (0.2485, 0, 0.118), m["gloss"], bevel=0.0035, segments=2)
    for y in (-0.062, 0.062):
        lib.box((0.004, 0.030, 0.009), (0.2532, y, 0.120), m["head"], bevel=0.0015)
    lib.cylinder(0.006, 0.004, (0.2532, 0, 0.120), m["metal"], axis="x", segments=14)
    # Rear: tail lights and the charging contacts that meet the dock at 0.11 m.
    lib.box((0.006, 0.170, 0.046), (-0.2490, 0, 0.112), m["deck"], bevel=0.0025)
    for y in (-0.035, 0.035):
        lib.box((0.004, 0.038, 0.018), (-0.2530, y, 0.110), m["copper"], bevel=0.0015)
    for y in (-0.072, 0.072):
        lib.box((0.004, 0.012, 0.026), (-0.2530, y, 0.114), m["tail"], bevel=0.0015)
    # Deck: seams, lidar seat, camera foot, e-stop, screen, status light, screws.
    for x in (-0.075, 0.165):
        lib.box((0.0022, 0.300, 0.001), (x, 0, 0.1852), m["gloss"], bevel=0)
    lib.cylinder(0.062, 0.008, (0.05, 0, 0.189), m["metal"], segments=40, bevel=0.0025)
    lib.cylinder(0.051, 0.004, (0.05, 0, 0.195), m["gloss"], segments=40)
    lib.box((0.040, 0.066, 0.008), (0.232, 0, 0.187), m["deck"], bevel=0.003)
    lib.cylinder(0.031, 0.006, (-0.178, 0.095, 0.188), m["yellow"], segments=28, bevel=0.002)
    lib.cylinder(0.012, 0.014, (-0.178, 0.095, 0.197), m["metal"], segments=16)
    lib.cylinder(0.022, 0.012, (-0.178, 0.095, 0.208), m["red"], segments=28, bevel=0.005)
    tilt = math.radians(-32)
    lib.box((0.062, 0.096, 0.012), (-0.165, -0.06, 0.201), m["deck"], bevel=0.004, rot=(0, tilt, 0))
    lib.box(
        (0.050, 0.082, 0.0015), (-0.1683, -0.06, 0.2063), m["screen"], bevel=0, rot=(0, tilt, 0)
    )
    for i, w in enumerate((0.046, 0.030, 0.038)):
        x = -0.1817 + i * 0.012
        lib.box(
            (0.004, w, 0.0008),
            (x, -0.06, 0.1990 + i * 0.0075),
            m["led" if i else "ok"],
            bevel=0,
            rot=(0, tilt, 0),
        )
    lib.cylinder(0.007, 0.005, (-0.095, 0.09, 0.187), m["ok"], segments=14, bevel=0.0015)
    for x in (-0.205, -0.045, 0.19):
        for y in (-0.135, 0.135):
            lib.cylinder(0.0055, 0.002, (x, y, 0.1855), m["metal"], segments=10)
    for obj in bpy.context.scene.collection.objects:
        obj.location.z -= AXLE


def wheel(m):
    lib.cylinder(0.0722, 0.040, (0, 0, 0), m["rubber"], axis="y", segments=48, bevel=0.007)
    for k in range(32):  # tread blocks
        a = math.tau * k / 32
        lib.box(
            (0.0085, 0.017, 0.004),
            (0.073 * math.cos(a), 0.0085 * (1 if k % 2 else -1), 0.073 * math.sin(a)),
            m["rubber"],
            bevel=0.001,
            rot=(0, math.pi / 2 - a, 0),
        )
    for side in (-1, 1):
        lib.cylinder(
            0.050, 0.003, (0, side * 0.0202, 0), m["metal"], axis="y", segments=40, bevel=0.0008
        )
        lib.cylinder(0.041, 0.002, (0, side * 0.0216, 0), m["deck"], axis="y", segments=36)
        for k in range(5):
            a = math.tau * k / 5 + 0.3
            lib.box(
                (0.028, 0.0028, 0.010),
                (0.028 * math.cos(a), side * 0.0228, 0.028 * math.sin(a)),
                m["metal"],
                bevel=0.0012,
                rot=(0, -a, 0),
            )
        lib.cylinder(
            0.016, 0.006, (0, side * 0.0235, 0), m["metal"], axis="y", segments=24, bevel=0.0015
        )
        lib.cylinder(0.007, 0.0015, (0, side * 0.0270, 0), m["accent"], axis="y", segments=16)


def caster(m):
    bm = bmesh.new()
    bmesh.ops.create_uvsphere(bm, u_segments=20, v_segments=14, radius=0.030)
    lib.box_uv(bm, bm.faces, 1.0)
    lib.finish(bm, m["metal"])
    lib.cylinder(0.034, 0.016, (0, 0, 0.012), m["deck"], segments=28, bevel=0.003)


def lidar(m):
    def ring(radius, z0, z1, mat, bevel=0.0):
        lib.cylinder(radius, z1 - z0, (0, 0, (z0 + z1) / 2 - SCAN), mat, segments=48, bevel=bevel)

    ring(0.045, 0.196, 0.212, m["deck"], 0.003)
    ring(0.0455, 0.212, 0.2145, m["led"])
    ring(0.0425, 0.2145, 0.242, m["gloss"], 0.001)
    ring(0.045, 0.242, 0.2545, m["deck"], 0.004)
    ring(0.020, 0.2540, 0.2555, m["metal"])


def camera(m):
    lib.box((0.024, 0.104, 0.030), (-0.016, 0, 0), m["metal"], bevel=0.008, segments=3)
    lib.box((0.003, 0.094, 0.022), (-0.004, 0, 0), m["gloss"], bevel=0.0012)
    for y, r in ((-0.030, 0.0075), (0.002, 0.0085), (0.032, 0.0075)):
        lib.cylinder(r + 0.0015, 0.002, (-0.0022, y, 0), m["deck"], axis="x", segments=20)
        lib.cylinder(r, 0.0015, (-0.0013, y, 0), m["gloss"], axis="x", segments=20, bevel=0.0005)
    lib.cylinder(0.0018, 0.001, (-0.0022, -0.014, 0.004), m["ok"], axis="x", segments=8)


for name, build in (
    ("rover_body", body),
    ("rover_wheel", wheel),
    ("rover_caster", caster),
    ("rover_lidar", lidar),
    ("rover_camera", camera),
):
    lib.reset()
    build(mats())
    lib.export(name, directory=lib.ROBOT_MESHES, embed=True)

    obj = bpy.context.view_layer.objects.active
    corners = [v.co for v in obj.data.vertices]
    low = [min(c[i] for c in corners) for i in range(3)]
    high = [max(c[i] for c in corners) for i in range(3)]
    print("BOUNDS", name, [round(v, 4) for v in low], [round(v, 4) for v in high])
    offset = {
        "rover_body": (0, AXLE),
        "rover_lidar": (0.05, SCAN),
        "rover_camera": (0.262, 0.205),
    }.get(name)
    if offset:
        assert high[2] + offset[1] <= 0.256, f"{name} reaches the scan plane"
        if name != "rover_camera":
            assert high[0] + offset[0] <= 0.261, f"{name} sticks out in front of the camera"
