"""Textures drawn from the ones that are already in the repository, no download needed.

usage: python more_textures.py      (needs pillow and numpy; run it after textures.py)

Cartons reuse the plain card of carton_a, everything else is painted here from noise.
"""

from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

OUT = Path(__file__).resolve().parents[2] / "src/rover_gazebo/models/textures"
RNG = np.random.default_rng(21)
CELL = 340


def save(image, name, quality=84):
    if not isinstance(image, Image.Image):
        image = Image.fromarray(np.clip(image, 0, 255).astype(np.uint8))
    image.save(OUT / f"{name}.jpg", quality=quality, optimize=True)


def font(px):
    return ImageFont.load_default(size=px)


def noise(size, cells):
    """Smooth value noise in 0..1 that tiles."""
    tiled = Image.fromarray((np.tile(RNG.random((cells, cells)), (3, 3)) * 255).astype(np.uint8))
    big = np.asarray(tiled.resize((size * 3, size * 3), Image.BICUBIC), np.float32) / 255
    return big[size : 2 * size, size : 2 * size]


def card(tint, saturation):
    """The unprinted bottom of carton_a in another colour."""
    atlas = Image.open(OUT / "carton_a.jpg")
    plain = np.asarray(atlas.crop((2 * CELL, CELL, 3 * CELL, 2 * CELL)), np.float32)
    grey = plain.mean(2, keepdims=True)
    colour = grey + (plain - grey) * saturation
    return np.clip(colour * np.array(tint), 0, 255).astype(np.uint8)


def label(draw, x, y, code):
    draw.rectangle([x, y, x + 118, y + 74], fill=(232, 232, 228))
    draw.text((x + 8, y + 6), code, fill=(20, 20, 20), font=font(20))
    at = x + 8
    while at < x + 104:
        bar = int(RNG.integers(2, 6))
        draw.rectangle([at, y + 38, at + bar - 1, y + 66], fill=(20, 20, 20))
        at += bar + int(RNG.integers(2, 5))


def printed_cartons():
    """Atlas cells: +X, -X, +Y, -Y, top, bottom (see lib.atlas_uv)."""
    styles = {
        "e": ((1.42, 1.62, 1.95), 0.35, (24, 74, 140), (214, 220, 226), "SPARE PARTS", "VR-0118"),
        "f": ((0.98, 0.97, 0.95), 0.75, (150, 34, 26), (190, 160, 120), "FRAGILE", "VR-2207"),
        "g": ((1.36, 1.50, 1.70), 0.45, (30, 98, 70), (206, 210, 200), "FILTERS 24x", "VR-0561"),
    }
    for key, (tint, saturation, ink, tape, title, code) in styles.items():
        atlas = Image.new("RGB", (CELL * 3, CELL * 2))
        for index in range(6):
            face = Image.fromarray(card(tint, saturation))
            draw = ImageDraw.Draw(face)
            if index == 4:
                draw.rectangle([0, CELL * 0.42, CELL, CELL * 0.58], fill=tape)
                draw.line([0, CELL / 2, CELL, CELL / 2], fill=(110, 100, 90), width=2)
            elif index < 4:
                draw.rectangle([0, int(CELL * 0.70), CELL, int(CELL * 0.86)], fill=ink)
                middle = (CELL / 2, CELL * 0.78)
                draw.text(middle, title, fill=(238, 238, 232), font=font(38), anchor="mm")
                draw.text((CELL * 0.08, CELL * 0.08), "VR", fill=ink, font=font(84))
                if index in (0, 3):
                    label(draw, int(CELL * 0.58), int(CELL * 0.36), code)
            edge = Image.new("L", (CELL, CELL), 0)
            ImageDraw.Draw(edge).rectangle([5, 5, CELL - 6, CELL - 6], fill=255)
            edge = np.asarray(edge.filter(ImageFilter.GaussianBlur(5)), np.float32)[..., None] / 255
            worn = np.asarray(face, np.float32) * (0.72 + 0.28 * edge)
            face = Image.fromarray(worn.astype(np.uint8))
            atlas.paste(face, ((index % 3) * CELL, (index // 3) * CELL))
        save(atlas, f"carton_{key}", 82)


def sack():
    """Woven plastic sacks, printed once per repeat."""
    size = 256
    weave = (
        10
        * np.sin(np.arange(size) * np.pi / 2)[None, :]
        * np.sin(np.arange(size) * np.pi / 2)[:, None]
    )
    base = np.array((196, 186, 164), np.float32) * (0.82 + 0.28 * noise(size, 5))[..., None]
    image = Image.fromarray(np.clip(base + weave[..., None], 0, 255).astype(np.uint8))
    draw = ImageDraw.Draw(image)
    draw.rectangle([0, 104, size, 152], fill=(48, 92, 70))
    draw.text((size / 2, 128), "PELLETS 25 kg", fill=(222, 220, 206), font=font(30), anchor="mm")
    save(image, "sack", 80)


def lettering():
    """Big painted letters for the walls: ink on the colour of the metal."""
    for name, text, back, ink in (
        ("wall_a", "A", (38, 66, 112), (226, 228, 226)),
        ("wall_b", "B", (38, 66, 112), (226, 228, 226)),
        ("wall_c", "C", (38, 66, 112), (226, 228, 226)),
        ("wall_d", "D", (38, 66, 112), (226, 228, 226)),
    ):
        size = 320
        image = Image.new("RGB", (size, size), back)
        draw = ImageDraw.Draw(image)
        px = 250 if len(text) == 1 else 220
        draw.text((size / 2, size / 2), text, fill=ink, font=font(px), anchor="mm")
        grime = (0.86 + 0.2 * noise(size, 9))[..., None]
        save(np.asarray(image, np.float32) * grime, name, 82)


def coatings():
    """Floor paint in the grain of the concrete, worn through where the concrete is rough."""
    size = 1024
    floor = Image.open(OUT / "floor_albedo.jpg").resize((size, size), Image.LANCZOS)
    floor = np.asarray(floor, np.float32)
    light = floor.mean(2)
    around = Image.fromarray(np.pad(light, 96, mode="wrap").astype(np.uint8))
    around = np.asarray(around.filter(ImageFilter.GaussianBlur(24)), np.float32)[96:-96, 96:-96]
    fine = light / around
    for name, colour, wear in (
        ("coat_green", (66, 106, 84), 0.70),
        ("coat_blue", (74, 92, 116), 0.70),
        ("coat_white", (200, 200, 192), 0.68),
    ):
        patches = 0.30 * noise(size, 9) + 0.35 * noise(size, 40) + 0.35 * noise(size, 160)
        bare = np.clip((patches + 1.2 * np.abs(fine - 1) - wear) * 6, 0, 0.75)[..., None]
        dirt = (0.86 + 0.2 * noise(size, 5))[..., None]
        paint = np.array(colour, np.float32) * fine[..., None] ** 1.5 * dirt
        save(paint * (1 - bare) + floor * bare, name, 80)


def wall_lower():
    """The lower part of the walls in a darker, scuffed paint."""
    wall = np.asarray(Image.open(OUT / "wall_albedo.jpg").convert("RGB"), np.float32)
    size = wall.shape[0]
    scuffs = Image.new("L", (size, size), 0)
    draw = ImageDraw.Draw(scuffs)
    for _ in range(70):
        x, y, length = RNG.integers(0, size), RNG.integers(0, size), RNG.integers(20, 130)
        draw.line([x, y, x + length, y + RNG.integers(-5, 6)], fill=int(RNG.integers(40, 150)))
    scuffs = np.asarray(scuffs.filter(ImageFilter.GaussianBlur(1)), np.float32)[..., None] / 255
    paint = wall / wall.mean() * np.array((104, 122, 138), np.float32)
    paint *= (0.88 + 0.2 * noise(size, 4))[..., None]
    save(paint * (1 - scuffs) + 60 * scuffs, "wall_lower", 80)


def paper(draw, x, y, w, h, title, ink, lines=True):
    draw.rectangle([x + 4, y + 5, x + w + 4, y + h + 5], fill=(70, 74, 80))
    draw.rectangle([x, y, x + w, y + h], fill=(226, 226, 220))
    draw.rectangle([x, y, x + w, y + 36], fill=ink)
    draw.text((x + w / 2, y + 18), title, fill=(236, 236, 230), font=font(23), anchor="mm")
    if lines:
        for k in range(int((h - 60) / 18)):
            end = x + w - 14 - int(RNG.integers(0, int(w * 0.45)))
            draw.line(
                [x + 14, y + 54 + k * 18, end, y + 54 + k * 18], fill=(120, 122, 124), width=4
            )


def boards():
    """What hangs on the walls of a warehouse: 1.6 x 0.7 m each."""
    w, h = 960, 420
    blue, red, green, amber = (34, 72, 128), (158, 34, 28), (28, 104, 66), (206, 146, 20)
    ink = (34, 38, 44)

    def board(back):
        image = Image.new("RGB", (w, h), back)
        draw = ImageDraw.Draw(image)
        draw.rectangle([0, 0, w - 1, h - 1], outline=(150, 154, 158), width=12)
        return image, draw

    # A shadow board with tape, knives and a scanner over the packing tables.
    packing, draw = board((206, 208, 206))
    draw.rectangle([12, 12, w - 13, 86], fill=blue)
    draw.text((40, 49), "PACKING STATION", fill=(236, 236, 232), font=font(50), anchor="lm")
    for x in range(40, w - 20, 24):
        for y in range(106, h - 20, 24):
            draw.ellipse([x - 2, y - 2, x + 2, y + 2], fill=(150, 152, 152))
    for k, colour in enumerate(((176, 132, 74), (176, 132, 74), (60, 96, 150), (196, 60, 40))):
        x = 92 + k * 104
        draw.ellipse([x - 42, 140, x + 42, 224], fill=colour)
        draw.ellipse([x - 21, 161, x + 21, 203], fill=(206, 208, 206))
    for k in range(5):
        x = 66 + k * 66
        draw.rounded_rectangle([x, 270, x + 22, 330], 8, fill=(200, 140, 20))
        draw.polygon([(x + 3, 330), (x + 19, 330), (x + 19, 378)], fill=(96, 100, 104))
    draw.rounded_rectangle([440, 262, 530, 306], 12, fill=ink)
    draw.polygon([(478, 306), (512, 306), (524, 380), (490, 380)], fill=ink)
    paper(draw, 580, 112, 160, 226, "ORDERS", ink)
    paper(draw, 764, 112, 160, 226, "PACK LIST", green)

    notice, draw = board((60, 84, 108))
    paper(draw, 44, 44, 190, 270, "SHIFT PLAN", blue)
    paper(draw, 262, 60, 170, 230, "NOTICE", red)
    paper(draw, 462, 40, 250, 180, "WEEK 24", green, lines=False)
    for k in range(7):
        top = 200 - int(RNG.integers(30, 100))
        draw.rectangle([482 + k * 31, top, 504 + k * 31, 204], fill=green)
    paper(draw, 742, 52, 176, 250, "FIRE PLAN", red)
    paper(draw, 472, 246, 220, 130, "5S CHECK", amber)

    safety, draw = board((226, 226, 220))
    draw.rectangle([12, 12, w - 13, 96], fill=green)
    draw.text((w / 2, 54), "SAFETY FIRST", fill=(238, 238, 232), font=font(58), anchor="mm")
    for k, (colour, text) in enumerate(((blue, "HI-VIS"), (blue, "SHOES"), (red, "NO ENTRY"))):
        x = 130 + k * 200
        draw.ellipse([x - 70, 128, x + 70, 268], fill=colour)
        if colour == red:
            draw.rectangle([x - 46, 186, x + 46, 210], fill=(236, 236, 230))
        elif text == "HI-VIS":
            draw.polygon([(x - 36, 156), (x - 12, 156), (x, 186), (x + 12, 156), (x + 36, 156),
                          (x + 36, 242), (x - 36, 242)], fill=(236, 236, 230))  # fmt: skip
        else:
            draw.polygon([(x - 34, 160), (x - 2, 160), (x + 2, 200), (x + 44, 216), (x + 44, 236),
                          (x - 34, 236)], fill=(236, 236, 230))  # fmt: skip
        draw.text((x, 304), text, fill=ink, font=font(34), anchor="mm")
    draw.polygon([(790, 122), (890, 276), (690, 276)], fill=amber, outline=ink, width=8)
    draw.text((790, 226), "!", fill=ink, font=font(110), anchor="mm")
    draw.text((790, 304), "FORKLIFTS", fill=ink, font=font(34), anchor="mm")
    draw.text((w / 2, 366), "GIVE WAY TO ROBOTS", fill=red, font=font(44), anchor="mm")

    grime = np.asarray(Image.fromarray((noise(w, 6) * 255).astype(np.uint8)).crop((0, 0, w, h)))
    for name, image in (("packing", packing), ("notice", notice), ("safety", safety)):
        worn = np.asarray(image, np.float32) * (0.84 + 0.16 * grime / 255)[..., None]
        save(worn, f"board_{name}", 84)


if __name__ == "__main__":
    # Gazebo wants the roughness of the lit floor as a picture of its own.
    Image.open(OUT / "floor_orm.jpg").split()[1].save(OUT / "floor_rough.jpg", quality=82)
    printed_cartons()
    sack()
    lettering()
    coatings()
    wall_lower()
    boards()
