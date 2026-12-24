"""Turn the downloaded sources into the small shared textures the meshes reference.

usage: python textures.py <download dir>      (needs pillow and numpy)

"orm" images are glTF occlusion/roughness/metalness packs: G = roughness, B = metalness.
Every label and marking is drawn here; no brand or logo appears anywhere.
"""

import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

SRC = Path(sys.argv[1])
OUT = Path(__file__).resolve().parents[2] / "src/rover_gazebo/models/textures"
RNG = np.random.default_rng(7)


def load(name, kind, size, mode="RGB"):
    return Image.open(SRC / name / f"{name}_1K-JPG_{kind}.jpg").convert(mode).resize((size, size))


def save(image, name, quality=84):
    if not isinstance(image, Image.Image):
        image = Image.fromarray(np.clip(image, 0, 255).astype(np.uint8))
    image.save(OUT / f"{name}.jpg", quality=quality, optimize=True)


def arr(image):
    return np.asarray(image, dtype=np.float32)


def noise(size, cells):
    """Smooth value noise in 0..1 that tiles."""
    small = RNG.random((cells, cells)).astype(np.float32)
    wrapped = np.tile(small, (3, 3))
    tiled = Image.fromarray((wrapped * 255).astype(np.uint8))
    big = tiled.resize((size * 3, size * 3), Image.BICUBIC)
    return arr(big)[size : 2 * size, size : 2 * size] / 255


def orm(rough, metal=0.0):
    rough = np.asarray(rough, dtype=np.float32)
    out = np.empty((*rough.shape, 3), np.float32)
    out[..., 0] = 255
    out[..., 1] = rough
    out[..., 2] = metal * 255
    return out


def floor():
    """One 4 x 4 m tile of polished, worn concrete with a saw-cut joint on two edges."""
    base = "concrete_floor_worn_001"
    size = 2048
    diff = arr(Image.open(SRC / f"{base}_diff_2k.jpg").convert("RGB"))
    nor = arr(Image.open(SRC / f"{base}_nor_gl_2k.jpg").convert("RGB"))
    rough = arr(Image.open(SRC / f"{base}_rough_2k.jpg").convert("L"))
    mean = diff.mean((0, 1))
    diff = (diff - mean) * 1.15 + np.array([128, 126, 121], np.float32)
    blotch = noise(size, 6) * 0.6 + noise(size, 23) * 0.4
    diff *= (0.88 + 0.24 * blotch)[..., None]
    rough = 62 + (rough - rough.mean()) * 0.5 + 70 * noise(size, 9)
    joint = np.zeros((size, size), bool)
    joint[:5, :] = joint[:, :5] = True
    diff[joint] *= 0.42
    rough[joint] = 230
    nor[:3, :, 1] = 80
    nor[3:6, :, 1] = 176
    nor[:, :3, 0] = 176
    nor[:, 3:6, 0] = 80
    save(diff, "floor_albedo", 82)
    save(nor, "floor_normal", 88)
    save(orm(rough), "floor_orm", 80)


def surface(source, name, size, tint=None, gain=1.0, rough_scale=1.0, metal=0.0, contrast=1.0):
    colour = arr(load(source, "Color", size))
    mean = colour.mean((0, 1))
    colour = mean + (colour - mean) * contrast
    if tint is not None:
        grey = colour.mean(2, keepdims=True) / colour.mean()
        colour = grey * np.array(tint, np.float32)
    save(colour * gain, f"{name}_albedo")
    save(load(source, "NormalGL", size), f"{name}_normal", 88)
    save(orm(arr(load(source, "Roughness", size, "L")) * rough_scale, metal), f"{name}_orm", 80)


def paints():
    """Coloured industrial paint: one shared normal and roughness, one albedo per colour."""
    size = 512
    scratches = arr(load("PaintedMetal004", "Color", size))
    # Bare or whitened metal in the source is where the red channel dominance disappears.
    wear = np.clip((scratches[..., 1] - 45) / 140, 0, 1)[..., None]
    colours = {
        "orange": (232, 96, 16),
        "blue": (28, 62, 122),
        "yellow": (236, 182, 16),
        "white": (214, 216, 214),
        "grey": (112, 118, 124),
        "dark": (46, 49, 54),
        "red": (170, 34, 28),
        "green": (44, 116, 76),
    }
    grime = (0.9 + 0.2 * noise(size, 7))[..., None]
    for name, rgb in colours.items():
        # Furniture and walls are cleaner than the steel that fork trucks knock into.
        scuff, dirt = (0.05, 0.3) if name in ("white", "grey") else (0.25, 0.7)
        colour = np.array(rgb, np.float32) * (1 + (grime - 1) * dirt)
        colour = colour * (1 - scuff * wear) + np.array((150, 148, 144), np.float32) * scuff * wear
        save(colour, f"paint_{name}")
    save(load("PaintedMetal004", "NormalGL", size), "paint_normal", 85)
    rough = arr(load("PaintedMetal004", "Roughness", size, "L"))
    save(orm(95 + (rough - rough.mean()) * 0.6 + 30 * noise(size, 11)), "paint_orm", 78)


def markings():
    size = 512
    concrete = np.array((125, 123, 118), np.float32)
    for name, rgb in {"yellow": (228, 180, 30), "white": (206, 206, 200)}.items():
        worn = np.clip((noise(size, 40) * 0.5 + noise(size, 150) * 0.5 - 0.58) * 4, 0, 1)
        colour = np.array(rgb, np.float32) * (0.86 + 0.2 * noise(size, 12))[..., None]
        save(colour * (1 - worn[..., None]) + concrete * worn[..., None], f"marking_{name}")


def font(px):
    return ImageFont.load_default(size=px)


def barcode(draw, x, y, w, h):
    while w > 0:
        bar = int(RNG.integers(2, 7))
        draw.rectangle([x, y, x + bar - 1, y + h], fill=(20, 20, 20))
        x += bar + int(RNG.integers(2, 6))
        w -= bar + 4


def shipping_label(width, height, code):
    image = Image.new("RGB", (width, height), (228, 228, 222))
    draw = ImageDraw.Draw(image)
    draw.rectangle([0, 0, width - 1, height // 5], fill=(30, 30, 30))
    draw.text((8, 2), "VR LOGISTICS", fill=(240, 240, 240), font=font(height // 7))
    draw.text((8, height // 4), code, fill=(20, 20, 20), font=font(height // 4))
    barcode(draw, 10, height * 6 // 10, width - 24, height // 4)
    return image


def cartons():
    """Atlas per carton style: 3 x 2 cells = +X, -X, +Y, -Y, top, bottom (see lib.carton)."""
    cell = 340
    card = arr(load("Cardboard004", "Color", cell))
    card += (card.mean(2, keepdims=True) - card) * 0.22  # less saturated than the scan
    styles = {
        "a": ((1.0, 1.0, 1.0), (150, 108, 62), "SKU 4471-A"),
        "b": ((0.88, 0.86, 0.84), (176, 150, 112), "SKU 0932-C"),
        "c": ((1.12, 1.14, 1.18), (60, 92, 160), "SKU 7719-B"),
        "d": ((0.78, 0.76, 0.74), (190, 176, 140), "SKU 2056-F"),
    }
    for key, (tint, tape, code) in styles.items():
        atlas = Image.new("RGB", (cell * 3, cell * 2))
        for index in range(6):
            face = Image.fromarray(np.clip(card * np.array(tint) * 1.04, 0, 255).astype(np.uint8))
            draw = ImageDraw.Draw(face)
            draw.rectangle([0, 0, cell - 1, cell - 1], outline=(132, 98, 58), width=3)
            if index == 4:  # top: flap seam under tape
                draw.rectangle([0, cell * 0.41, cell, cell * 0.59], fill=tape)
                draw.line([0, cell / 2, cell, cell / 2], fill=(90, 66, 40), width=2)
            elif index < 4:
                flap = cell * (0.14 if index < 2 else 0)
                draw.rectangle([cell * 0.41, 0, cell * 0.59, flap], fill=tape)
            if index in (0, 3):
                face.paste(shipping_label(190, 118, code), (int(cell * 0.2), int(cell * 0.36)))
            if index in (1, 2):
                x, y = int(cell * 0.62), int(cell * 0.58)
                ink = (70, 48, 30)
                for dx in (0, 46):  # "this way up" arrows
                    head = [(x + dx, y + 24), (x + dx + 18, y), (x + dx + 36, y + 24)]
                    draw.polygon(head, fill=ink)
                    draw.rectangle([x + dx + 12, y + 24, x + dx + 24, y + 58], fill=ink)
                draw.rectangle([x, y + 66, x + 82, y + 72], fill=ink)
                where = (int(cell * 0.1), int(cell * 0.2))
                draw.text(where, "HANDLE WITH CARE", fill=ink, font=font(24))
            atlas.paste(face, ((index % 3) * cell, (index // 3) * cell))
        save(atlas, f"carton_{key}", 82)


def plates():
    """Small printed plates: rack aisle labels, charger panel, dock number, office screen."""

    def plate(name, size, back, ink, lines):
        image = Image.new("RGB", size, back)
        draw = ImageDraw.Draw(image)
        step = size[1] / (len(lines) + 1)
        for i, (text, px) in enumerate(lines):
            draw.text((size[0] / 2, step * (i + 1)), text, fill=ink, font=font(px), anchor="mm")
        save(image, name, 88)

    yellow, black = (236, 182, 16), (20, 20, 20)
    plate("plate_load", (256, 128), yellow, black, [("MAX LOAD 800 kg", 28), ("PER LEVEL", 24)])
    plate(
        "plate_charger",
        (256, 256),
        (28, 34, 40),
        (90, 230, 150),
        [("CHARGE", 46), ("48 V  DC", 30), ("READY", 36)],
    )
    plate("plate_dock", (256, 256), yellow, black, [("DOCK", 60), ("01", 110)])
    plate(
        "plate_screen",
        (256, 160),
        (18, 40, 66),
        (150, 210, 255),
        [("ORDERS  24", 34), ("PACKED  17", 34)],
    )

    image = Image.new("RGB", (512, 64), (236, 182, 16))
    draw = ImageDraw.Draw(image)
    for x in range(-64, 576, 64):
        draw.polygon([(x, 64), (x + 32, 64), (x + 96, 0), (x + 64, 0)], fill=(24, 24, 24))
    save(image, "hazard", 88)


def people():
    """Clothing and skin of the two MakeHuman people from Gazebo Fuel, downscaled."""
    base = SRC / "Walking/materials/textures"
    for source, name, size in (
        ("young_lightskinned_male_diffuse", "person_skin", 1024),
        ("jeans_basic_diffuse", "person_jeans", 1024),
        ("jeans01_normals", "person_jeans_normal", 512),
        ("tshirt02_texture", "person_shirt", 512),
        ("tshirt02_normals", "person_shirt_normal", 512),
        ("male02_diffuse_black", "person_hair", 512),
        ("green_eye", "person_eye", 128),
    ):
        image = Image.open(base / f"{source}.png").convert("RGB")
        save(image.resize((size, size), Image.LANCZOS), name, 86)


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    floor()
    surface("PaintedPlaster017", "wall", 1024, tint=(196, 198, 194))
    surface(
        "CorrugatedSteel005",
        "cladding",
        1024,
        tint=(186, 192, 196),
        rough_scale=1.15,
        metal=0.15,
        contrast=0.3,
    )
    surface("Metal009", "brushed", 512, gain=1.15, metal=1.0)
    surface("Planks021", "wood", 1024, gain=0.88)
    surface("Rubber004", "rubber", 512)
    paints()
    markings()
    cartons()
    plates()
    people()
    total = sum(p.stat().st_size for p in OUT.glob("*.jpg"))
    print(f"{len(list(OUT.glob('*.jpg')))} textures, {total / 1e6:.1f} MB")
