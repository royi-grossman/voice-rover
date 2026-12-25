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
    """Big painted letters for the walls and the dock door: ink on the colour of the metal."""
    for name, text, back, ink in (
        ("wall_a", "A", (38, 66, 112), (226, 228, 226)),
        ("wall_b", "B", (38, 66, 112), (226, 228, 226)),
        ("wall_c", "C", (38, 66, 112), (226, 228, 226)),
        ("wall_d", "D", (38, 66, 112), (226, 228, 226)),
        ("door_number", "01", (192, 197, 197), (38, 44, 54)),
    ):
        size = 320
        image = Image.new("RGB", (size, size), back)
        draw = ImageDraw.Draw(image)
        px = 250 if len(text) == 1 else 220
        draw.text((size / 2, size / 2), text, fill=ink, font=font(px), anchor="mm")
        grime = (0.86 + 0.2 * noise(size, 9))[..., None]
        save(np.asarray(image, np.float32) * grime, name, 82)


if __name__ == "__main__":
    # Gazebo wants the roughness of the lit floor as a picture of its own.
    Image.open(OUT / "floor_orm.jpg").split()[1].save(OUT / "floor_rough.jpg", quality=82)
    printed_cartons()
    sack()
    lettering()
