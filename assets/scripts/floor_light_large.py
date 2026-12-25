"""The floor light of the large warehouse: bake_floor.py and floor_light.py for the other hall.

usage: python floor_light_large.py [samples]      (needs bpy, pillow, numpy and pyyaml)

Computes the soft light of the lamps, skylights and the open truck with ray tracing, paints the
traces of traffic into it, and writes models/textures/floor_large_light.jpg. The why is explained in
those two scripts. Run it again after build_world_large.py or placements_large.py changed something
on the floor.
"""

import json
import math
import random
import sys
from pathlib import Path

import bpy  # isort: skip  (first, or the bpy package has no mathutils yet)
import numpy as np
import yaml
from PIL import Image, ImageDraw, ImageFilter

sys.path.insert(0, str(Path(__file__).parent))
import lib  # noqa: E402
from build_world_large import imported  # noqa: E402

PACKAGE = lib.REPO / "src/rover_gazebo"
LAYOUT = PACKAGE / "config/warehouse_large.yaml"
BAKED, SCALE = 24, 64  # pixels per metre: the light is soft, the marks are finer
MIDDLE = 2.5  # baked irradiance that becomes two thirds of a full pixel, as in floor_light.py
UNLIT = {
    "roof_large",
    "roof_purlin_large",
    "ceiling_truss_large",
    "dock_yard",
    "daylight_sky",
    "facade_docks",
    "facade_side",
}
RNG = np.random.default_rng(8)

# Where fork trucks and the tugger drive, metres.
PATHS = [
    [(-5.6, -2.3), (-1.0, -2.25), (4.6, -2.3), (5.55, -3.0), (5.6, -10.6)],
    [(-5.4, -2.35), (0.0, -2.35), (4.7, -2.2), (5.65, -3.2), (5.5, -10.4)],
    [(14.6, -10.0), (12.9, -9.6), (10.9, -7.6), (10.4, -4.0), (11.0, -1.0), (12.6, 0.6)],
    [(14.6, -9.8), (11.5, -7.4), (7.4, -5.0), (6.6, -1.5), (4.2, 1.5), (4.2, 11.0)],
    [(14.7, -4.0), (13.7, -2.2), (12.0, -0.6), (6.5, 0.1), (0.0, 0.0), (-8.0, -0.4)],
    [(14.7, 2.0), (13.6, 0.8), (11.4, 0.7), (7.0, 0.3), (1.0, 0.4), (0.2, 2.4), (0.2, 11.2)],
    [(0.3, 11.0), (0.1, 5.0), (0.4, 1.6), (-1.4, 0.4), (-6.0, 0.2)],
    [(-4.1, 9.2), (-4.1, 4.0), (-4.2, 1.8), (-5.4, 0.4), (-7.4, 0.0)],
    [(-7.2, 9.0), (-7.1, 4.0), (-7.0, 0.0), (-7.2, -5.0), (-7.0, -9.0)],
    [(-11.5, 10.0), (-11.5, 7.0), (-12.4, 5.9), (-13.0, 2.6), (-13.4, -1.0), (-13.4, -3.8)],
    [(-13.4, -4.0), (-11.0, -4.4), (-7.6, -4.6), (-6.6, -2.8), (-5.0, -2.2)],
    [(-14.9, -11.6), (-14.0, -9.4), (-9.0, -8.7), (-5.0, -8.2), (-4.6, -5.8), (-6.2, -3.6)],
    [(-12.8, -11.8), (-12.2, -9.2), (-8.6, -8.5), (-6.8, -6.4), (-6.7, -3.4)],
    [(7.3, -11.5), (7.2, -7.0), (6.8, -2.0), (7.3, 2.0), (4.6, 4.0), (4.3, 9.0)],
    [(14.0, 4.6), (13.4, 3.4), (11.0, 1.8), (7.0, 0.6), (3.0, 0.1), (-3.0, -0.1)],
]


def lamp(x, y, z, size, watts, colour, spread=180):
    data = bpy.data.lights.new("area", "AREA")
    data.shape = "RECTANGLE"
    data.size, data.size_y = size
    data.energy, data.color, data.spread = watts, colour, math.radians(spread)
    obj = bpy.data.objects.new("area", data)
    obj.location = (x, y, z)
    bpy.context.scene.collection.objects.link(obj)


def build(layout, data):
    cache = {}
    items = [(i["model"], i["xyz"], i["yaw"]) for i in data["instances"]]
    items += [(p["model"], (*p["pose"][:2], 0.0), p["pose"][2]) for p in layout["props"]]
    for model, xyz, yaw in items:
        if model in UNLIT:
            continue
        if model not in cache:
            cache[model] = imported(model)
        obj = bpy.data.objects.new(model, cache[model])
        bpy.context.scene.collection.objects.link(obj)
        obj.location, obj.rotation_euler = xyz, (0, 0, yaw)
    width, depth = layout["size"]
    pale = lib.flat("ceiling", (0.6, 0.6, 0.6), 0.9)
    lib.box((width, depth, 0.02), (0, 0, 5.4), pale, bevel=0)
    # The same light per square metre as in the smaller hall.
    for x in layout["lamps"]["x"]:
        for y in layout["lamps"]["y"]:
            lamp(x, y, 4.0, (0.5, 0.5), 400, (1.0, 0.84, 0.64), spread=120)
    for x in (-8.0, 0.0, 8.0):
        lamp(x, 0, 5.3, (1.1, depth - 2.4), 880, (0.72, 0.86, 1.0))
    lamp(19.7, -10.0, 2.4, (5.5, 1.3), 90, (1.0, 0.97, 0.92))  # in the truck


def bake(layout, data, samples):
    lib.reset()
    build(layout, data)
    x, y = (v / 2 + 0.2 for v in layout["size"])
    size = (round(2 * x * BAKED), round(2 * y * BAKED))
    white = lib.flat("floor_white", (0.62, 0.61, 0.58), 1.0)
    corners = [(-x, -y, 0), (x, -y, 0), (x, y, 0), (-x, y, 0)]
    floor = lib.polygon(corners, white, uvs=[(0, 0), (1, 0), (1, 1), (0, 1)])
    image = bpy.data.images.new("light", *size, float_buffer=True)
    node = white.node_tree.nodes.new("ShaderNodeTexImage")
    node.image = image
    white.node_tree.nodes.active = node
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.samples = samples
    scene.cycles.max_bounces = 4
    scene.cycles.caustics_reflective = scene.cycles.caustics_refractive = False
    scene.world = bpy.data.worlds.new("dark")
    bpy.ops.object.select_all(action="DESELECT")
    floor.select_set(True)
    bpy.context.view_layer.objects.active = floor
    bpy.ops.object.bake(type="DIFFUSE", pass_filter={"DIRECT", "INDIRECT"}, margin=0)
    return np.array(image.pixels[:], np.float32).reshape(size[1], size[0], 4)[::-1, :, :3]


def noise(shape, cell):
    """Smooth noise in 0..1 with features of about `cell` metres."""
    step = cell * SCALE
    small = RNG.random((math.ceil(shape[0] / step) + 3, math.ceil(shape[1] / step) + 3))
    image = Image.fromarray((small * 255).astype(np.uint8))
    big = image.resize((round(image.width * step), round(image.height * step)), Image.BICUBIC)
    return np.asarray(big, np.float32)[: shape[0], : shape[1]] / 255


def curve(points, steps=30):
    """A Catmull-Rom curve through the points."""
    p = np.array([points[0], *points, points[-1]], float)
    t = np.arange(steps)[:, None] / steps
    pieces = [
        0.5 * (2 * b + (c - a) * t + (2 * a - 5 * b + 4 * c - d) * t**2
               + (3 * b - a - 3 * c + d) * t**3)
        for a, b, c, d in zip(p, p[1:], p[2:], p[3:], strict=False)
    ]  # fmt: skip
    return np.vstack([*pieces, p[-1:]])


def wear(layout, size):
    """A factor around 1 per pixel and colour: rubber, stains, and lanes polished by traffic."""
    shape = (size[1], size[0])
    x0, y0 = (v / 2 + 0.2 for v in layout["size"])
    rng = random.Random(4)
    marks, lane = np.zeros(shape, np.float32), Image.new("L", size, 0)
    for path in PATHS:
        for _ in range(2):
            line = curve([(x + rng.gauss(0, 0.12), y + rng.gauss(0, 0.12)) for x, y in path])
            along = np.gradient(line, axis=0)
            along /= np.linalg.norm(along, axis=1, keepdims=True) + 1e-9
            across = along[:, ::-1] * (-1, 1)
            layer = Image.new("L", size, 0)
            draw = ImageDraw.Draw(layer)
            for side in (-0.42, 0.42):
                track = (line + side * across) * (1, -1) + (x0, y0)
                draw.line([tuple(p) for p in track * SCALE], 110, round(0.13 * SCALE), "curve")
            marks = np.minimum(255, marks + np.asarray(layer))
            middle = [tuple(p) for p in (line * (1, -1) + (x0, y0)) * SCALE]
            ImageDraw.Draw(lane).line(middle, fill=255, width=round(1.3 * SCALE))
    marks = Image.fromarray(marks.astype(np.uint8)).filter(ImageFilter.GaussianBlur(1.8))
    lane = np.asarray(lane.filter(ImageFilter.GaussianBlur(22)), np.float32) / 255
    # Rubber only sticks in places: break the marks up along their length.
    marks = np.asarray(marks, np.float32) / 255
    marks *= np.clip(noise(shape, 0.9) * 2.4 - 0.7, 0, 1) * (0.55 + 0.45 * noise(shape, 0.05))
    stains = np.clip((noise(shape, 0.7) * noise(shape, 2.2) - 0.42) * 5, 0, 1)
    cloud = 0.76 + 0.44 * (0.6 * noise(shape, 3.1) + 0.4 * noise(shape, 0.8))
    factor = cloud * (1 + 0.1 * lane) * (1 - 0.8 * marks) * (1 - 0.18 * stains)
    warm = np.array((1.0, 0.985, 0.96), np.float32)
    return factor[..., None] * np.where(stains[..., None] > 0.05, warm, 1.0)


def main():
    samples = int(sys.argv[1]) if len(sys.argv) > 1 else 128
    layout = yaml.safe_load(LAYOUT.read_text())
    data = json.loads(LAYOUT.with_name(layout["placements"]).read_text())
    light = bake(layout, data, samples)
    print("irradiance: median", np.median(light, (0, 1)), "99.9%", np.percentile(light, 99.9))
    for axis in (0, 1):  # take the sampling noise out
        light = (np.roll(light, 1, axis) + 2 * light + np.roll(light, -1, axis)) / 4
    size = tuple(round((v + 0.4) * SCALE) for v in layout["size"])
    channels = [
        np.asarray(Image.fromarray(light[..., c]).resize(size, Image.BICUBIC)) for c in range(3)
    ]
    # Half of the floor's light is live and even, so the contrast of this half is raised.
    value = 1 - np.exp(-((np.stack(channels, -1).clip(0) / MIDDLE) ** 1.8))
    value = (value * wear(layout, size)).clip(0, 1)
    srgb = np.where(value <= 0.0031308, value * 12.92, 1.055 * value ** (1 / 2.4) - 0.055)
    path = lib.TEXTURES / "floor_large_light.jpg"
    Image.fromarray((srgb * 255).round().astype(np.uint8)).save(path, quality=86, optimize=True)
    print(path, size, f"{path.stat().st_size / 1e3:.0f} kB")


if __name__ == "__main__":
    main()
