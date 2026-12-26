"""Turn the baked floor light into a texture and paint the traces of traffic into it.

usage: python floor_light.py <baked.npy>      (needs pillow, numpy and pyyaml)

The concrete texture repeats every 4 m. The light map covers the whole floor once, so tyre marks,
stains and polished lanes belong here: they break up the repetition at no extra cost.
"""

import math
import random
import sys
from pathlib import Path

import numpy as np
import yaml
from PIL import Image, ImageDraw, ImageFilter

PACKAGE = Path(__file__).resolve().parents[2] / "src/rover_gazebo"
SCALE = 80  # pixels per metre of the result
MIDDLE = 2.5  # baked irradiance that becomes two thirds of a full pixel
RNG = np.random.default_rng(3)


def noise(shape, cell):
    """Smooth noise in 0..1 with features of about `cell` metres."""
    step = cell * SCALE
    small = RNG.random((math.ceil(shape[0] / step) + 3, math.ceil(shape[1] / step) + 3))
    image = Image.fromarray((small * 255).astype(np.uint8))
    big = image.resize((round(image.width * step), round(image.height * step)), Image.BICUBIC)
    return np.asarray(big, np.float32)[: shape[0], : shape[1]] / 255


def tyre_paths(layout):
    """Where fork trucks drive: up and down the aisles, across them, and to the dock."""
    rng = random.Random(4)
    width, depth = layout["size"]
    racks = [r for r in layout["racks"] if r["name"].startswith("rack_")]
    xs = sorted(r["pose"][0] for r in racks)
    middle = racks[0]["pose"][1]
    reach = racks[0]["size"][1] / 2
    aisles = [xs[0] - 1.5] + [(a + b) / 2 for a, b in zip(xs, xs[1:], strict=False)]
    aisles.append(xs[-1] + 1.5)
    south, north = middle - reach - 1.3, middle + reach + 1.0
    lines = []
    for x in aisles:
        for _ in range(2):
            dx = rng.uniform(-0.18, 0.18)
            turn = rng.choice((-1, 1))
            lines.append([(x + dx, north - 0.5), (x - dx, middle), (x + dx, south + 1.0)])
            bend = (x + dx + 0.25 * turn, south + 0.3)
            lines.append([(x + dx, south + 1.2), bend, (x + 1.6 * turn, south)])
    for y in (south, north, south - 0.5):
        step = (width - 3) / 5
        lines.append(
            [(-width / 2 + 1.5 + i * step, y + rng.uniform(-0.15, 0.15)) for i in range(6)]
        )
    for y in (-0.6, 0.7):
        lines.append([(xs[-1] + 1.4, y * 4), (xs[-1] + 3.0, y * 1.5), (width / 2 - 0.4, y)])
    return lines


def smooth(points, steps=40):
    """A Catmull-Rom curve through the points."""
    p = [points[0], *points, points[-1]]
    result = []
    for a, b, c, d in zip(p, p[1:], p[2:], p[3:], strict=False):
        for k in range(steps):
            t = k / steps
            result.append(
                tuple(
                    0.5
                    * (
                        2 * b[i]
                        + (c[i] - a[i]) * t
                        + (2 * a[i] - 5 * b[i] + 4 * c[i] - d[i]) * t * t
                        + (3 * b[i] - a[i] - 3 * c[i] + d[i]) * t**3
                    )
                    for i in (0, 1)
                )
            )
    return [*result, points[-1]]


def wear(layout, size):
    """A factor around 1 per pixel and colour: dirt below, polish above."""
    shape = (size[1], size[0])
    x0, y0 = layout["size"][0] / 2 + 0.2, layout["size"][1] / 2 + 0.2

    def pixel(x, y):
        return ((x + x0) * SCALE, (y0 - y) * SCALE)

    marks = Image.new("L", size, 0)
    lane = Image.new("L", size, 0)
    for line in tyre_paths(layout):
        curve = smooth(line)
        ImageDraw.Draw(lane).line([pixel(*p) for p in curve], fill=255, width=round(1.3 * SCALE))
        for side in (-0.42, 0.42):
            track = []
            for a, b in zip(curve, curve[1:], strict=False):
                d = math.dist(a, b) or 1.0
                nx, ny = -(b[1] - a[1]) / d, (b[0] - a[0]) / d
                track.append(pixel(a[0] + side * nx, a[1] + side * ny))
            layer = Image.new("L", size, 0)
            ImageDraw.Draw(layer).line(track, fill=150, width=round(0.13 * SCALE), joint="curve")
            marks = Image.fromarray(
                np.maximum(np.asarray(marks), np.asarray(layer))
                + (np.minimum(np.asarray(marks), np.asarray(layer)) // 2)
            )
    marks = np.asarray(marks.filter(ImageFilter.GaussianBlur(2.2)), np.float32) / 255
    lane = np.asarray(lane.filter(ImageFilter.GaussianBlur(28)), np.float32) / 255
    # Rubber only sticks in places: break the marks up along their length.
    marks *= np.clip(noise(shape, 0.9) * 2.4 - 0.7, 0, 1) * (0.55 + 0.45 * noise(shape, 0.05))

    stains = np.clip((noise(shape, 0.7) * noise(shape, 2.2) - 0.42) * 5, 0, 1)
    cloud = 0.76 + 0.44 * (0.6 * noise(shape, 3.1) + 0.4 * noise(shape, 0.8))
    factor = cloud * (1 + 0.1 * lane) * (1 - 0.8 * marks) * (1 - 0.18 * stains)
    warm = np.array((1.0, 0.985, 0.96), np.float32)
    return factor[..., None] * np.where(stains[..., None] > 0.05, warm, 1.0)


def main():
    layout = yaml.safe_load((PACKAGE / "config/warehouse.yaml").read_text())
    light = np.load(sys.argv[1])
    size = tuple(round((v + 0.4) * SCALE) for v in layout["size"])
    for axis in (0, 1):  # take the sampling noise out
        light = (np.roll(light, 1, axis) + 2 * light + np.roll(light, -1, axis)) / 4
    channels = [
        np.asarray(Image.fromarray(light[..., c]).resize(size, Image.BICUBIC)) for c in range(3)
    ]
    # Half of the floor's light is live and even, so the contrast of this half is raised.
    value = 1 - np.exp(-((np.stack(channels, -1).clip(0) / MIDDLE) ** 1.8))
    value *= wear(layout, size)
    value = value.clip(0, 1)
    srgb = np.where(value <= 0.0031308, value * 12.92, 1.055 * value ** (1 / 2.4) - 0.055)
    path = PACKAGE / "models/textures/floor_light.jpg"
    Image.fromarray((srgb * 255).round().astype(np.uint8)).save(path, quality=88, optimize=True)
    print(path, f"{path.stat().st_size / 1e3:.0f} kB")


main()
