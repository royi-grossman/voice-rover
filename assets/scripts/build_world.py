"""Generate the warehouse meshes: blender -b -P build_world.py [-- name ...]

Every asset has its origin on the floor at the centre of its footprint unless noted, so that a
model pose taken from warehouse.yaml (with z = 0) places it.
"""

import itertools
import json
import math
import random
import sys
from pathlib import Path

import bpy  # isort: skip  (first, or the bpy package has no bmesh yet)
import bmesh
from mathutils import Matrix

sys.path.insert(0, str(Path(__file__).parent))
import lib  # noqa: E402

ASSETS = {}
ROOF = 5.35  # underside of the roof deck


def asset(fn):
    ASSETS[fn.__name__] = fn
    return fn


def mats():
    return dict(
        wood=lib.surface("wood"),
        steel=lib.surface("brushed"),
        rubber=lib.surface("rubber"),
        blue=lib.paint("blue"),
        orange=lib.paint("orange"),
        yellow=lib.paint("yellow"),
        white=lib.paint("white"),
        grey=lib.paint("grey"),
        dark=lib.paint("dark"),
        red=lib.paint("red"),
        green=lib.paint("green"),
        black=lib.flat("black_plastic", (0.06, 0.06, 0.07), 0.45),
        hole=lib.flat("hole", (0.015, 0.02, 0.03), 0.9),
        zinc=lib.flat("zinc", (0.62, 0.64, 0.66), 0.38, 0.9),
    )


def picture(name, rough=0.7, **extra):
    return lib.material(name, name, rough=rough, **extra)


# ---------------------------------------------------------------------------- pallets and cartons


def pallet_parts(lx, ly, m):
    """A block pallet, 0.144 m high: boards run along x."""
    wood = m["wood"]
    parts = []
    boards = 5
    width = min(0.145, ly / boards - 0.02)
    for i in range(boards):
        y = -ly / 2 + width / 2 + i * (ly - width) / (boards - 1)
        parts.append(lib.box((lx, width, 0.022), (0, y, 0.133), wood))
    for x in (-lx / 2 + 0.06, 0, lx / 2 - 0.06):
        parts.append(lib.box((0.11, ly, 0.022), (x, 0, 0.111), wood))
        for y in (-ly / 2 + 0.05, 0, ly / 2 - 0.05):
            parts.append(lib.box((0.11, 0.095, 0.078), (x, y, 0.061), wood, bevel=0.005))
    for y in (-ly / 2 + 0.05, 0, ly / 2 - 0.05):
        parts.append(lib.box((lx, 0.095, 0.022), (0, y, 0.011), wood))
    return parts


def carton_mat(style):
    return lib.material(f"carton_{style}", f"carton_{style}", rough=0.82)


def carton_box(size, center, style, yaw=0.0):
    return lib.box(size, center, carton_mat(style), bevel=0.006, rot=(0, 0, yaw), atlas=True)


@asset
def pallet_eur(m):
    pallet_parts(1.2, 0.8, m)


def carton(size, style):
    carton_box(size, (0, 0, size[2] / 2), style)


@asset
def carton_small(m):
    carton((0.35, 0.30, 0.18), "a")  # the size of the low obstacles in the layout


@asset
def carton_medium(m):
    carton((0.45, 0.32, 0.28), "b")


@asset
def carton_large(m):
    carton((0.60, 0.40, 0.38), "c")


@asset
def carton_cube(m):
    carton((0.34, 0.34, 0.34), "d")


def stack(rng, z, nx, ny, layers, height, styles, lx=0.95, ly=0.99, gap_top=0):
    for layer in range(layers):
        for i in range(nx):
            for j in range(ny):
                if layer == layers - 1 and gap_top and rng.random() < gap_top:
                    continue
                sx, sy = lx / nx - 0.008, ly / ny - 0.008
                x = -lx / 2 + lx / nx * (i + 0.5) + rng.uniform(-0.004, 0.004)
                y = -ly / 2 + ly / ny * (j + 0.5) + rng.uniform(-0.004, 0.004)
                carton_box(
                    (sx, sy, height - 0.003),
                    (x, y, z + layer * height + height / 2),
                    rng.choice(styles),
                    rng.uniform(-0.025, 0.025),
                )


# Rack loads: footprint 0.96 (x, rack depth) by 1.0 (y), at most 0.80 high.
@asset
def load_cartons_a(m):
    pallet_parts(0.96, 1.0, m)
    stack(random.Random(1), 0.144, 2, 2, 2, 0.31, "aab")


@asset
def load_cartons_b(m):
    pallet_parts(0.96, 1.0, m)
    stack(random.Random(5), 0.144, 2, 3, 3, 0.21, "bdbd", gap_top=0.45)


@asset
def load_cartons_c(m):
    pallet_parts(0.96, 1.0, m)
    stack(random.Random(9), 0.144, 3, 2, 2, 0.26, "cac", gap_top=0.3)


@asset
def load_wrapped(m):
    pallet_parts(0.96, 1.0, m)
    stack(random.Random(3), 0.144, 2, 2, 3, 0.205, "abd", lx=0.91, ly=0.95)
    # The shrink film is added by the world generator: Gazebo ignores glTF alpha blending.


@asset
def load_printed(m):
    """White and printed cartons of three products."""
    pallet_parts(0.96, 1.0, m)
    stack(random.Random(2), 0.144, 2, 2, 2, 0.31, "eeg", gap_top=0.2)


@asset
def load_mixed(m):
    pallet_parts(0.96, 1.0, m)
    stack(random.Random(8), 0.144, 2, 3, 2, 0.30, "fgfe", gap_top=0.25)


@asset
def load_totes(m):
    """Plastic totes with ribs and lids, three high."""
    pallet_parts(0.96, 1.0, m)
    rng = random.Random(6)
    grey = lib.flat("tote_grey", (0.42, 0.45, 0.48), 0.5)
    for layer in range(3):
        for x in (-0.235, 0.235):
            for y in (-0.33, 0.0, 0.33):
                if layer == 2 and rng.random() < 0.3:
                    continue
                z = 0.144 + layer * 0.205
                colour = m["blue"] if rng.random() < 0.6 else rng.choice((grey, m["red"]))
                lib.box((0.42, 0.29, 0.18), (x, y, z + 0.09), colour, bevel=0.012)
                lib.box((0.455, 0.32, 0.024), (x, y, z + 0.186), colour, bevel=0.006)
                for side in (-1, 1):
                    end = x + side * 0.2115
                    lib.box((0.008, 0.11, 0.03), (end, y, z + 0.13), m["black"], bevel=0)
                    for dy in (-0.11, 0.11):
                        lib.box((0.01, 0.018, 0.15), (end, y + dy, z + 0.09), colour, bevel=0)
                    if (side + layer) % 2:
                        tag = lib.flat("tote_label", (0.9, 0.9, 0.87), 0.7)
                        lib.box((0.009, 0.1, 0.05), (end, y, z + 0.07), tag, bevel=0)


@asset
def load_sacks(m):
    """Filled plastic sacks laid crosswise, seven layers of soft pillows."""
    pallet_parts(0.96, 1.0, m)
    cloth = lib.material("sack", "sack", rough=0.75, tile=0.5)
    rng = random.Random(12)
    for layer in range(6):
        z = 0.144 + layer * 0.102 + 0.054
        across = layer % 2
        for i in (-1, 0, 1):
            for j in (-1, 1):
                size = (0.45, 0.32, 0.112) if across else (0.31, 0.48, 0.112)
                x, y = (j * 0.232, i * 0.325) if across else (i * 0.315, j * 0.245)
                turn = rng.uniform(-0.03, 0.03)
                lib.box(size, (x, y, z), cloth, bevel=0.05, rot=(0, 0, turn), segments=3)


@asset
def load_pallets(m):
    """A stack of empty pallets."""
    for level in range(5):
        parts = pallet_parts(0.94, 0.98, m)
        for part in parts:
            part.location.z += 0.1445 * level


def drum_parts(x, y, z, radius, height, mat, m):
    lib.cylinder(radius * 0.96, height, (x, y, z + height / 2), mat, segments=24, bevel=0.008)
    for frac in (0.02, 0.34, 0.66, 0.98):
        lib.cylinder(radius, 0.022, (x, y, z + height * frac), mat, segments=24, bevel=0.006)
    lib.cylinder(radius * 0.86, 0.008, (x, y, z + height + 0.002), m["dark"], segments=24)
    for dx in (-radius * 0.5, radius * 0.45):
        lib.cylinder(0.032, 0.014, (x + dx, y, z + height + 0.012), m["zinc"], segments=10)


@asset
def load_drums(m):
    pallet_parts(0.96, 1.0, m)
    for i, x in enumerate((-0.24, 0.24)):
        for j, y in enumerate((-0.25, 0.25)):
            drum_parts(x, y, 0.144, 0.232, 0.62, m["blue" if (i + j) % 3 else "green"], m)


@asset
def drum(m):
    drum_parts(0, 0, 0, 0.29, 0.88, m["blue"], m)


# ------------------------------------------------------------------------------------- racking

RACK_LENGTH = 6.5
BAY = 2.14


@asset
def rack_frame(m):
    """6.5 m long (y), 1.0 m deep (x): three bays, floor level and one beam level."""
    posts = [-RACK_LENGTH / 2 + 0.04 + i * BAY for i in range(4)]
    for y in posts:
        for x in (-0.465, 0.465):
            lib.box((0.065, 0.08, 1.86), (x, y, 0.93), m["blue"], bevel=0.008)
            lib.box((0.11, 0.11, 0.012), (x * 0.99, y, 0.006), m["dark"])
            face = x + math.copysign(0.0332, x)
            for k in range(30):
                z = 0.12 + k * 0.056
                for dy in (-0.018, 0.018):
                    lib.decal(0.009, 0.024, (face, y + dy, z), m["hole"], "+x" if x > 0 else "-x")
        for z in (0.2, 1.05, 1.75):
            lib.beam((-0.43, y, z), (0.43, y, z), 0.028, m["blue"])
        lib.beam((-0.43, y, 0.2), (0.43, y, 1.05), 0.022, m["blue"])
        lib.beam((0.43, y, 1.05), (-0.43, y, 1.75), 0.022, m["blue"])
    for a, b in zip(posts, posts[1:], strict=False):
        span = b - a - 0.08
        mid = (a + b) / 2
        for x in (-0.465, 0.465):
            lib.box((0.05, span, 0.09), (x, mid, 0.875), m["orange"], bevel=0.006)
            for y in (a + 0.055, b - 0.055):
                lib.box((0.058, 0.03, 0.14), (x, y, 0.875), m["orange"])
        for x in (-0.3, 0.0, 0.3):
            lib.box((0.02, span, 0.012), (x, mid, 0.914), m["zinc"], bevel=0)
        for k in range(13):
            y = a + 0.1 + k * (span - 0.12) / 12
            lib.box((0.9, 0.007, 0.007), (0, y, 0.925), m["zinc"], bevel=0)
        for x in (-0.492, 0.492):
            lib.decal(
                0.11,
                0.04,
                (x * 1.001, mid, 0.875),
                picture("marking_white"),
                "+x" if x > 0 else "-x",
            )
    for end, facing in ((-RACK_LENGTH / 2 - 0.001, "-y"), (RACK_LENGTH / 2 + 0.001, "+y")):
        lib.decal(0.07, 0.035, (-0.465, end, 1.45), picture("plate_load"), facing)


# ---------------------------------------------------------------------------------- work places


@asset
def crate(m):
    """The bay crate, 1.2 x 1.2 x 1.0."""
    wood = m["wood"]
    lib.box((1.14, 1.14, 0.90), (0, 0, 0.53), wood, bevel=0.004)
    for x in (-0.57, 0.57):
        for y in (-0.57, 0.57):
            lib.box((0.06, 0.06, 0.92), (x, y, 0.54), wood, bevel=0.006)
    for z in (0.13, 0.96):
        for s in (-0.585, 0.585):
            lib.box((1.2, 0.03, 0.08), (0, s, z), wood)
            lib.box((0.03, 1.14, 0.08), (s, 0, z), wood)
    for s in (-0.578, 0.578):
        lib.beam((-0.5, s, 0.17), (0.5, s, 0.92), 0.015, wood, height=0.08)
        lib.beam((s, -0.5, 0.17), (s, 0.5, 0.92), 0.015, wood, height=0.08)
    for x in (-0.5, 0, 0.5):
        lib.box((0.12, 1.18, 0.07), (x, 0, 0.035), wood)
    for k in range(7):
        lib.box((0.155, 1.16, 0.022), (-0.51 + k * 0.17, 0, 0.989), wood)


def tote(x, y, z, sx, sy, sz, mat, m):
    lib.box((sx, sy, sz), (x, y, z + sz / 2), mat, bevel=0.015)
    lib.box((sx + 0.02, sy + 0.02, 0.022), (x, y, z + sz), mat, bevel=0.006)
    lib.box((sx - 0.03, sy - 0.03, 0.004), (x, y, z + sz + 0.011), m["black"], bevel=0)


@asset
def packing_table(m):
    """1.6 (x) x 0.8 (y) x 0.9. The operator stands on the -y side."""
    for x in (-0.76, 0.76):
        for y in (-0.36, 0.36):
            lib.box((0.06, 0.06, 0.86), (x, y, 0.43), m["grey"])
    lib.box((1.6, 0.8, 0.045), (0, 0, 0.8775), m["wood"], bevel=0.006)
    lib.box((1.58, 0.78, 0.03), (0, 0, 0.105), m["grey"])
    for y in (-0.36, 0.36):
        lib.box((1.46, 0.03, 0.05), (0, y, 0.83), m["grey"])
    for i, x in enumerate((-0.48, 0.0, 0.48)):
        tote(x, 0, 0.12, 0.44, 0.72, 0.30, m["blue" if i != 1 else "grey"], m)
    carton_box((0.45, 0.32, 0.22), (-0.35, -0.08, 1.01), "b", 0.25)
    carton_box((0.30, 0.24, 0.14), (0.12, -0.18, 0.97), "a", -0.2)
    lib.box((0.035, 0.035, 0.42), (0.55, 0.3, 1.11), m["dark"])
    lib.box((0.42, 0.03, 0.27), (0.55, 0.27, 1.34), m["black"], bevel=0.008)
    lib.decal(
        0.39,
        0.24,
        (0.55, 0.2535, 1.34),
        picture("plate_screen", emit=(0.25, 0.4, 0.6), emit_strength=0.8),
        "-y",
    )
    lib.box((0.3, 0.12, 0.018), (0.5, -0.16, 0.909), m["black"])
    lib.cylinder(0.055, 0.05, (0.25, 0.22, 0.96), m["orange"], axis="y")
    lib.box((0.16, 0.06, 0.04), (0.25, 0.22, 0.92), m["dark"])
    lib.cylinder(0.075, 0.32, (-0.55, 0.28, 0.975), m["white"], axis="x")


@asset
def office_desk(m):
    """1.6 (x) x 0.8 (y) x 0.75. The chair side is -y."""
    top = lib.flat("laminate", (0.82, 0.80, 0.76), 0.35)
    lib.box((1.6, 0.8, 0.035), (0, 0, 0.732), top, bevel=0.006)
    for x in (-0.57, 0.57):
        lib.box((0.42, 0.72, 0.70), (x, 0, 0.36), m["white"], bevel=0.008)
        for z in (0.2, 0.42, 0.62):
            lib.box((0.14, 0.012, 0.018), (x, -0.365, z), m["zinc"])
    lib.box((0.72, 0.025, 0.55), (0, 0.33, 0.4), m["white"])
    lib.box((0.5, 0.36, 0.55), (0, 0.1, 0.28), m["grey"], bevel=0.02)
    lib.box((0.2, 0.16, 0.012), (0, 0.22, 0.756), m["black"])
    lib.box((0.04, 0.03, 0.2), (0, 0.24, 0.86), m["black"])
    lib.box((0.58, 0.025, 0.34), (0, 0.215, 1.03), m["black"], bevel=0.008)
    lib.decal(
        0.55,
        0.31,
        (0, 0.2015, 1.03),
        picture("plate_screen", emit=(0.25, 0.4, 0.6), emit_strength=0.8),
        "-y",
    )
    lib.box((0.42, 0.15, 0.02), (0, -0.14, 0.76), m["black"])
    lib.box((0.07, 0.11, 0.028), (0.32, -0.14, 0.763), m["black"], bevel=0.012)
    lib.cylinder(0.038, 0.095, (-0.45, -0.1, 0.797), m["red"], segments=16, bevel=0.005)


def partition(length, m):
    """Office partition along y, 0.12 thick: solid to 1.5 m (the collision box), glass above."""
    frame = m["zinc"]
    lib.box((0.10, length, 1.42), (0, 0, 0.75), m["white"], bevel=0.003)
    lib.box((0.12, length, 0.09), (0, 0, 0.045), m["dark"])
    lib.box((0.12, length, 0.06), (0, 0, 1.47), frame)
    lib.box((0.12, length, 0.06), (0, 0, 2.37), frame)
    panes = round(length / 0.9)
    for k in range(panes + 1):
        y = -length / 2 + 0.03 + k * (length - 0.06) / panes
        lib.box((0.12, 0.06, 0.92), (0, y, 1.92), frame)
        lib.box((0.108, 0.02, 1.38), (0, y, 0.77), frame, bevel=0)
    # The panes are added by the world generator: Gazebo ignores glTF alpha blending.


@asset
def partition_east(m):
    partition(3.5, m)


@asset
def partition_south(m):
    partition(3.0, m)  # place with yaw 90 degrees


# ------------------------------------------------------------------------------ building shell
# Wall pieces: the room-side face is the plane x = 0, facing +x; the piece occupies x <= 0
# (up to the 0.2 m of the collision wall). Width runs along y.


def corrugated(width, z0, z1, x, mat, pitch=0.2, depth=0.035, y=0.0):
    steps = round(width / pitch)
    pitch = width / steps
    profile = []
    for k in range(steps):
        y0 = y - width / 2 + k * pitch
        profile += [
            (y0, x),
            (y0 + pitch * 0.35, x),
            (y0 + pitch * 0.5, x - depth),
            (y0 + pitch * 0.85, x - depth),
        ]
    profile.append((y + width / 2, x))
    tile = mat.get("tile", 1.0)
    for (y0, x0), (y1, x1) in zip(profile, profile[1:], strict=False):
        lib.polygon(
            [(x0, y0, z0), (x1, y1, z0), (x1, y1, z1), (x0, y0, z1)],
            mat,
            uvs=[
                (y0 / tile, z0 / tile),
                (y1 / tile, z0 / tile),
                (y1 / tile, z1 / tile),
                (y0 / tile, z1 / tile),
            ],
        )


def wall_paint():
    return lib.material("wall_paint", "wall_albedo", rough=0.62, tile=lib.TILE["wall"])


def wall_lower():
    return lib.material("wall_lower", "wall_lower", rough=0.55, tile=lib.TILE["wall"])


def wall_cladding():
    """The ribs are geometry here, so no normal map: a second set of ribs only looked noisy."""
    return lib.material("cladding_wall", "cladding_albedo", rough=0.5, tile=lib.TILE["cladding"])


def wall_letter(name):
    """A painted steel sheet on the cladding, high above what the robot's sensors look at."""
    lib.box((0.006, 1.24, 1.24), (-0.034, 0, 3.4), lib.flat("letter_edge", (0.85, 0.86, 0.85)))
    lib.decal(1.16, 1.16, (-0.03, 0, 3.4), picture(name, rough=0.6), "+x")


@asset
def wall_letter_a(m):
    wall_letter("wall_a")


@asset
def wall_letter_b(m):
    wall_letter("wall_b")


@asset
def wall_letter_c(m):
    wall_letter("wall_c")


@asset
def wall_letter_d(m):
    wall_letter("wall_d")


@asset
def wall_panel(m):
    wall(m)


@asset
def wall_panel_packing(m):
    wall(m, "board_packing")


@asset
def wall_panel_notice(m):
    wall(m, "board_notice")


@asset
def wall_panel_safety(m):
    wall(m, "board_safety")


BOARD = ((-0.8, 0.8), (0.42, 1.12))  # y and z of a board on the wall


def wall(m, board=None):
    """2 m of wall: painted kick wall to 1.5 m (the collision height), cladding to the roof.

    A board is a piece of the wall's own surface, not something on it: the depth camera measures
    the same wall with and without.
    """
    lib.box((0.18, 2.0, 0.3), (-0.09, 0, 1.35), wall_paint(), bevel=0)
    lower = wall_lower()
    lib.box((0.18, 2.0, 1.2), (-0.10, 0, 0.6), lower, bevel=0)  # its front is behind the surface
    (y0, y1), (z0, z1) = BOARD if board else ((0, 0), (0, 0))
    for a, b, low, high in (
        (-1, 1, 0, z0),
        (-1, y0, z0, z1),
        (y1, 1, z0, z1),
        (-1, 1, z1, 1.2),
    ):
        if b > a and high > low:
            lib.polygon([(0, a, low), (0, b, low), (0, b, high), (0, a, high)], lower)
    if board:
        middle = (0, (y0 + y1) / 2, (z0 + z1) / 2)
        lib.decal(y1 - y0, z1 - z0, middle, picture(board, rough=0.5), "+x")
    lib.box((0.012, 2.0, 0.14), (0.001, 0, 0.07), m["dark"], bevel=0)
    lib.box((0.014, 2.0, 0.06), (0.0, 0, 1.2), m["yellow"], bevel=0)
    lib.box((0.2, 2.0, 0.07), (-0.09, 0, 1.53), m["grey"], bevel=0.006)
    corrugated(2.0, 1.56, ROOF, -0.04, wall_cladding())
    lib.box((0.05, 2.0, 0.08), (-0.035, 0, 2.75), m["grey"], bevel=0)
    for z in (4.03, ROOF - 0.05):
        lib.box((0.07, 2.0, 0.1), (-0.07, 0, z), m["grey"])


@asset
def wall_column(m):
    """Steel I-section, stands against the wall face every 4 m."""
    for x in (-0.085, 0.012):
        lib.box((0.014, 0.16, ROOF), (x, 0, ROOF / 2), m["grey"], bevel=0.003)
    lib.box((0.09, 0.016, ROOF), (-0.036, 0, ROOF / 2), m["grey"], bevel=0)
    lib.box((0.04, 0.2, 0.25), (0.002, 0, 0.125), m["yellow"])


def stencil(text, height, middle, x, band, y=0.0, colour=(0.13, 0.16, 0.21)):
    """The part of a painted text that lies between two heights, on a surface looking to +x."""
    ink = lib.flat("door_ink", colour, 0.5)
    curve = bpy.data.curves.new("stencil", "FONT")
    curve.body, curve.size = text, height / 0.7
    curve.align_x, curve.align_y = "CENTER", "CENTER"
    obj = bpy.data.objects.new("stencil", curve)
    bpy.context.scene.collection.objects.link(obj)
    bpy.context.view_layer.update()
    mesh = bpy.data.meshes.new_from_object(obj.evaluated_get(bpy.context.evaluated_depsgraph_get()))
    bpy.data.objects.remove(obj)
    bm = bmesh.new()
    bm.from_mesh(mesh)
    # Text lies in its xy plane: x becomes +y of the wall, y becomes up.
    bm.transform(Matrix(((0, 0, 1, x), (1, 0, 0, y), (0, 1, 0, middle), (0, 0, 0, 1))))
    for z, up in ((band[0], -1), (band[1], 1)):
        bmesh.ops.bisect_plane(
            bm,
            geom=list(bm.verts) + list(bm.edges) + list(bm.faces),
            plane_co=(0, 0, z),
            plane_no=(0, 0, up),
            clear_outer=True,
        )
    if not bm.faces:
        bm.free()
        return
    bm.normal_update()
    lib.box_uv(bm, bm.faces, 1.0)
    lib.finish(bm, ink, "stencil")


@asset
def dock_door(m, number=1):
    """4 m wide wall piece with a closed roller door; replaces two wall panels."""
    wall, clad = wall_paint(), wall_cladding()
    for s in (-1, 1):
        lib.box((0.18, 0.4, 2.8), (-0.09, s * 1.8, 2.6), wall, bevel=0)
        lib.box((0.18, 0.4, 1.2), (-0.09, s * 1.8, 0.6), wall_lower(), bevel=0)
        lib.box((0.07, 0.11, 3.1), (-0.015, s * 1.56, 1.55), m["dark"], bevel=0.008)
        for k in range(12):
            lib.box((0.012, 0.112, 0.13), (0.018, s * 1.56, 0.07 + k * 0.26), m["yellow"], bevel=0)
        lib.box((0.09, 0.2, 0.45), (0.035, s * 1.78, 0.32), m["rubber"], bevel=0.02)
        # Low enough for the robot's camera (0.205 m) to see sign C over it.
        lib.cylinder(0.07, 0.2, (0.16, s * 1.78, 0.1), m["yellow"], segments=16, bevel=0.01)
        lib.cylinder(0.11, 0.015, (0.16, s * 1.78, 0.008), m["dark"], segments=16)
    slats = lib.flat("door_slats", (0.72, 0.74, 0.74), 0.45)
    for k in range(18):
        z = 0.02 + k * 0.165
        lib.box((0.05, 3.02, 0.155), (-0.06, 0, z + 0.08), slats, bevel=0.018)
        # The number is painted on the flat part of each slat; the gaps between them run through.
        stencil(f"0{number}", 0.62, 2.45, -0.0345, (z + 0.022, z + 0.138))
    for y in (-0.75, 0.0, 0.75):
        lib.box((0.008, 0.36, 0.13), (-0.033, y, 1.66), lib.flat("window", (0.25, 0.32, 0.4), 0.05))
    lib.box((0.3, 3.3, 0.34), (-0.05, 0, 3.17), m["dark"], bevel=0.02)
    lib.box((0.18, 3.2, 0.66), (-0.09, 0, 3.67), clad, bevel=0)
    corrugated(4.0, 4.0, ROOF, -0.04, clad)
    lib.decal(0.55, 0.55, (0.105, 0, 3.6), picture("plate_dock"), "+x")
    lib.box((0.02, 0.6, 0.6), (0.092, 0, 3.6), m["dark"])
    lib.cylinder(
        0.05,
        0.05,
        (0.0, 1.8, 1.9),
        lib.flat("lamp_red", (0.8, 0.05, 0.03), 0.3, emit=(1.0, 0.1, 0.05), emit_strength=3),
        axis="x",
        segments=12,
    )
    lib.cylinder(
        0.05,
        0.05,
        (0.0, 1.8, 1.77),
        lib.flat("lamp_off", (0.05, 0.25, 0.1), 0.2),
        axis="x",
        segments=12,
    )


@asset
def ceiling_truss(m):
    """A 16 m roof truss along y with three high-bay lamps. Origin on the floor below it."""
    steel = m["grey"]
    low, high = 4.55, 5.15
    for z in (low, high):
        lib.box((0.08, 16.4, 0.08), (0, 0, z), steel, bevel=0.006)
    n = 20
    for k in range(n):
        a, b = -8 + 16 * k / n, -8 + 16 * (k + 1) / n
        lib.beam((0, a, low), (0, (a + b) / 2, high), 0.045, steel)
        lib.beam((0, (a + b) / 2, high), (0, b, low), 0.045, steel)
    glow = lib.flat("highbay_light", (1.0, 0.97, 0.9), 0.4, emit=(1.0, 0.96, 0.88), emit_strength=6)
    for y in (-4.6, 0.0, 4.6):
        lib.cylinder(0.012, 0.22, (0, y, low - 0.15), m["dark"], segments=8)
        lib.cylinder(0.09, 0.1, (0, y, low - 0.28), m["dark"], segments=20, bevel=0.01)
        lib.cylinder(0.27, 0.14, (0, y, low - 0.4), m["zinc"], segments=28, radius2=0.11)
        lib.cylinder(0.235, 0.012, (0, y, low - 0.475), glow, segments=28)
    for y in (-8.0, 8.0):
        lib.box((0.16, 0.16, 0.7), (0, y, 4.85), steel)


@asset
def roof_purlin(m):
    """A 6 m tie between two trusses, along x, origin on the floor below its middle."""
    lib.box((6.0, 0.06, 0.1), (0, 0, 5.22), m["grey"])


@asset
def roof(m):
    """The roof deck of the 24 x 16 m hall with three rows of translucent skylights."""
    lib.box((24.4, 16.4, 0.04), (0, 0, ROOF + 0.02), lib.surface("cladding"), bevel=0)
    sky = lib.flat("skylight", (0.86, 0.91, 0.97), 0.6, emit=(0.8, 0.88, 1.0), emit_strength=1)
    for x in (-6.0, 0.0, 6.0):
        lib.box((1.1, 13.6, 0.012), (x, 0, ROOF - 0.004), sky, bevel=0)
        for k in range(9):
            lib.box((1.14, 0.05, 0.03), (x, -6.8 + 1.7 * k, ROOF - 0.01), m["grey"], bevel=0)
    for y in (-5.9, 5.9):
        lib.cylinder(0.17, 23.6, (0, y, ROOF - 0.28), m["zinc"], axis="x", segments=18)


# ------------------------------------------------------------------------------------ equipment


@asset
def charging_station(m):
    """Wall-mounted dock: the wall face is x = 0, it sticks out towards +x."""
    lib.box((0.11, 0.46, 0.52), (0.055, 0, 0.34), m["dark"], bevel=0.025, segments=2)
    lib.box((0.02, 0.42, 0.10), (0.115, 0, 0.53), m["white"], bevel=0.006)
    lib.decal(
        0.17,
        0.17,
        (0.112, 0, 0.37),
        picture("plate_charger", emit=(0.1, 0.5, 0.3), emit_strength=0.8),
        "+x",
    )
    led = lib.flat("led_green", (0.1, 0.9, 0.4), 0.3, emit=(0.15, 1.0, 0.45), emit_strength=4)
    lib.box((0.006, 0.3, 0.018), (0.128, 0, 0.53), led, bevel=0)
    lib.box((0.06, 0.34, 0.07), (0.14, 0, 0.11), m["black"], bevel=0.012)
    for y in (-0.09, 0.09):
        lib.box(
            (0.02, 0.06, 0.028), (0.178, y, 0.11), lib.flat("copper", (0.85, 0.5, 0.28), 0.3, 1.0)
        )
    lib.box((0.34, 0.56, 0.008), (0.17, 0, 0.004), m["rubber"], bevel=0.002)
    lib.box((0.03, 0.03, 0.9), (0.02, 0.2, 1.05), m["black"], bevel=0.01)


@asset
def safety_barrier(m):
    """2 m guard rail along y."""
    for y in (-0.97, 0.97):
        lib.cylinder(0.045, 1.05, (0, y, 0.525), m["yellow"], segments=16, bevel=0.012)
        lib.box((0.18, 0.18, 0.015), (0, y, 0.008), m["dark"])
    for z in (0.26, 0.62, 0.98):
        lib.cylinder(0.032, 1.94, (0, 0, z), m["yellow"], axis="y", segments=14)


@asset
def pallet_jack(m):
    """Manual pallet truck, forks towards +x, about 1.55 x 0.55."""
    for y in (-0.19, 0.19):
        lib.box((1.12, 0.16, 0.05), (0.20, y, 0.06), m["red"], bevel=0.014)
        lib.cylinder(0.038, 0.09, (0.66, y, 0.04), m["rubber"], axis="y", segments=14)
    lib.box((0.18, 0.54, 0.16), (-0.42, 0, 0.13), m["red"], bevel=0.025)
    lib.cylinder(0.075, 0.26, (-0.48, 0, 0.31), m["red"], segments=18, bevel=0.012)
    lib.cylinder(0.03, 0.12, (-0.48, 0, 0.48), m["steel"], segments=12)
    for y in (-0.06, 0.06):
        lib.cylinder(0.1, 0.055, (-0.58, y, 0.1), m["rubber"], axis="y", segments=22, bevel=0.01)
        lib.cylinder(0.045, 0.06, (-0.58, y, 0.1), m["zinc"], axis="y", segments=16)
    lib.beam((-0.52, 0, 0.4), (-0.78, 0, 1.08), 0.04, m["dark"])
    for y in (-0.15, 0.15):
        lib.beam((-0.78, 0, 1.07), (-0.83, y, 1.2), 0.028, m["black"])
    lib.cylinder(0.02, 0.34, (-0.83, 0, 1.2), m["black"], axis="y", segments=12)


@asset
def forklift(m):
    """Parked counterbalance truck, forks towards +x, about 2.3 x 1.1 x 2.1."""
    body, dark, black, steel = m["orange"], m["dark"], m["black"], m["steel"]
    for x, r, w in ((0.42, 0.29, 0.24), (-0.72, 0.22, 0.2)):
        for y in (-0.45, 0.45):
            lib.cylinder(r, w, (x, y, r), m["rubber"], axis="y", segments=28, bevel=0.045)
            lib.cylinder(
                r * 0.55, w + 0.012, (x, y, r), m["white"], axis="y", segments=22, bevel=0.01
            )
            lib.cylinder(r * 0.18, w + 0.04, (x, y, r), dark, axis="y", segments=12)
    lib.box((1.25, 0.62, 0.42), (-0.22, 0, 0.42), body, bevel=0.04, segments=2)
    lib.box((0.5, 1.02, 0.62), (-0.93, 0, 0.66), body, bevel=0.14, segments=3)  # counterweight
    lib.box((0.34, 1.06, 0.06), (-0.93, 0, 0.99), dark, bevel=0.02)
    for y in (-0.42, 0.42):
        lib.box((0.82, 0.22, 0.34), (-0.12, y * 0.98, 0.52), body, bevel=0.05, segments=2)
        lib.box((0.5, 0.2, 0.04), (0.4, y, 0.62), dark, bevel=0.012)
    lib.box((0.55, 0.64, 0.2), (-0.45, 0, 0.72), dark, bevel=0.04)
    lib.box((0.36, 0.4, 0.12), (-0.46, 0, 0.86), black, bevel=0.045, segments=2)
    lib.box((0.11, 0.4, 0.42), (-0.65, 0, 1.1), black, bevel=0.045, segments=2)
    lib.box((0.2, 0.6, 0.36), (0.2, 0, 0.78), dark, bevel=0.05)
    lib.beam((0.14, 0, 0.9), (-0.06, 0, 1.12), 0.05, black)
    bpy_wheel(-0.08, 0, 1.15, m)
    for y in (-0.47, 0.47):  # overhead guard
        lib.beam((0.34, y, 0.66), (0.2, y, 2.08), 0.055, dark)
        lib.beam((-0.76, y, 0.98), (-0.7, y, 2.08), 0.055, dark)
        lib.beam((0.21, y, 2.08), (-0.72, y, 2.08), 0.055, dark)
    for x in (0.19, -0.08, -0.36, -0.7):
        lib.box((0.05, 0.96, 0.035), (x, 0, 2.09), dark)
    lib.cylinder(
        0.05,
        0.08,
        (-0.7, 0.3, 2.16),
        lib.flat("beacon", (1.0, 0.55, 0.05), 0.2, emit=(1.0, 0.5, 0.0), emit_strength=2),
    )
    for y in (-0.33, 0.33):  # mast
        lib.box((0.07, 0.07, 2.0), (0.68, y, 1.08), dark, bevel=0.006)
        lib.box((0.05, 0.045, 1.9), (0.735, y * 0.82, 1.05), steel, bevel=0.004)
        lib.cylinder(0.022, 1.2, (0.6, y * 0.55, 0.8), steel, segments=14)
    for z in (0.3, 1.2, 2.04):
        lib.box((0.06, 0.66, 0.08), (0.68, 0, z), dark)
    for z in (0.3, 0.62):
        lib.box((0.04, 0.86, 0.1), (0.79, 0, z), dark)
    for y in (-0.23, 0.23):
        lib.box((0.055, 0.12, 0.72), (0.825, y, 0.42), steel, bevel=0.008)
        lib.box((0.92, 0.12, 0.045), (1.28, y, 0.055), steel, bevel=0.008)
    for y in (-0.36, -0.12, 0.12, 0.36):
        lib.box((0.025, 0.025, 0.6), (0.79, y, 0.95), dark, bevel=0)
    lib.box((0.035, 0.86, 0.04), (0.79, 0, 1.25), dark)
    lamp = lib.flat("headlamp", (0.95, 0.95, 0.9), 0.1, emit=(1, 0.97, 0.9), emit_strength=1.5)
    for y in (-0.5, 0.5):
        lib.box((0.05, 0.1, 0.07), (0.3, y * 0.98, 1.55), lamp, bevel=0.012)
    for y, facing in ((-0.533, "-y"), (0.533, "+y")):
        lib.decal(0.5, 0.0625, (-0.12, y, 0.45), picture("hazard"), facing)


def bpy_wheel(x, y, z, m):
    import bpy

    bpy.ops.mesh.primitive_torus_add(
        major_radius=0.15,
        minor_radius=0.016,
        major_segments=24,
        minor_segments=8,
        location=(x, y, z),
        rotation=(0, math.radians(55), 0),
    )
    obj = bpy.context.object
    obj.data.materials.append(m["black"])


# ----------------------------------------------------------------------------------------- signs
# The tag plate and its textured quads stay exactly as world_gen.py makes them
# (plate 0.02 x 0.40 x 0.52, faces at x = +-0.011). These parts only surround the plate.


@asset
def sign_frame(m):
    """Frame around the plate, outside its 0.40 x 0.52 outline. Origin at the plate centre."""
    for y in (-0.208, 0.208):
        lib.box((0.02, 0.016, 0.552), (0, y, 0), m["zinc"], bevel=0.003)
    for z in (-0.268, 0.268):
        lib.box((0.02, 0.40, 0.016), (0, 0, z), m["zinc"], bevel=0.003)


@asset
def sign_bracket(m):
    """Two arms from the frame to the wall towards +y. Origin at the plate centre."""
    for z in (-0.2, 0.2):
        lib.box((0.016, 0.036, 0.03), (0, 0.233, z), m["dark"])
    lib.box((0.06, 0.012, 0.5), (0, 0.247, 0), m["dark"])


# ------------------------------------------------------------------------------------------ floor
# Both are authored in world coordinates: place them at the world origin.


def layout_data():
    return json.loads((lib.REPO / "src/rover_gazebo/config/placements.json").read_text())


def light_uv(objects):
    """A second set of texture coordinates, once over the whole floor, for the light map."""
    width, depth = (v + 0.4 for v in layout_data()["floor"])
    for obj in objects:
        layer = obj.data.uv_layers.new(name="light")
        for loop, uv in zip(obj.data.loops, layer.data, strict=True):
            x, y, _ = obj.data.vertices[loop.vertex_index].co
            uv.uv = (x / width + 0.5, y / depth + 0.5)


@asset
def floor(m):
    floor_pieces("floor", lib.surface("floor"))


def floor_pieces(kind, mat):
    """The cells of the floor with one coating. All lie in one plane: no sensor can feel paint."""
    width, depth = layout_data()["floor"]
    inlays = layout_data()["inlays"]
    x, y = width / 2 + 0.2, depth / 2 + 0.2
    xs = sorted({-x, x, *(r[k] for r in inlays for k in (1, 3))})
    ys = sorted({-y, y, *(r[k] for r in inlays for k in (2, 4))})
    objects = []
    for y0, y1 in itertools.pairwise(ys):
        for x0, x1 in itertools.pairwise(xs):
            cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
            over = [r[0] for r in inlays if r[1] < cx < r[3] and r[2] < cy < r[4]]
            if (over or ["floor"])[-1] == kind:
                corners = [(x0, y0, 0), (x1, y0, 0), (x1, y1, 0), (x0, y1, 0)]
                objects.append(lib.polygon(corners, mat))
    light_uv(objects)


def coat(name):
    floor_pieces(name, lib.material(name, name, rough=0.4, tile=lib.TILE["floor"]))


@asset
def floor_coat_green(m):
    coat("coat_green")


@asset
def floor_coat_blue(m):
    coat("coat_blue")


@asset
def floor_coat_white(m):
    coat("coat_white")


def markings(name):
    paint = lib.material(name, name, rough=0.45, tile=0.8)
    objects = []
    for index, (kind, points, height) in enumerate(layout_data()["markings"]):
        if kind == name:
            # Staggered heights, so that crossing lines never z-fight.
            z = height + 0.00002 * (index % 25)
            objects.append(lib.polygon([(px, py, z) for px, py in points], paint))
    light_uv(objects)


# One mesh per paint: a mesh with a light map can only have one material in Gazebo.
@asset
def floor_marking_white(m):
    markings("marking_white")


@asset
def floor_marking_yellow(m):
    markings("marking_yellow")


def main():
    names = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else list(ASSETS)
    for name in names:
        lib.reset()
        ASSETS[name](mats())
        lib.export(name)


if __name__ == "__main__":
    main()
