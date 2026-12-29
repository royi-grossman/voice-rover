"""The look of the boxes the arm handles: cardboard, coloured tape round it, a shipping label.

The robot knows them by their size and by the tape. Everything is drawn here, the font is Pillow's
built-in one.
"""

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

BAND = (0.042, 0.016)  # m below the lid, lower and upper edge: the coloured tape, all the way round
LABEL = (0.052, 0.042)
LABEL_FOOT = 0.022
CLEAR = 0.014, 0.006  # m of cardboard at least above and below it: the arm looks for that at the tape
TAPE = 0.030
SCALE = 8000  # pixels per metre
KRAFT = (186, 142, 96)


def pixels(metres: float) -> int:
    return round(metres * SCALE)


def cardboard(width: float, height: float, seed: int) -> Image.Image:
    """Kraft paper: long fibres, faint vertical flutes, edges a little worn."""
    w, h = pixels(width), pixels(height)
    noise = np.random.default_rng(seed)
    fibres = cv2.GaussianBlur(noise.normal(0, 1, (h, w)), (0, 0), sigmaX=5, sigmaY=1.5)
    blotches = cv2.resize(noise.normal(0, 1, (6, 5)), (w, h), interpolation=cv2.INTER_CUBIC)
    flutes = np.sin(np.arange(w) * 2 * np.pi / pixels(0.004))
    x, y = np.meshgrid(np.arange(w), np.arange(h))
    edge = np.minimum.reduce([x, y, w - 1 - x, h - 1 - y]) / pixels(0.002)
    light = 1 + 0.014 * fibres / fibres.std() + 0.02 * blotches + 0.010 * flutes
    light = light * (0.80 + 0.20 * np.clip(edge, 0, 1))
    return Image.fromarray(np.clip(np.array(KRAFT) * light[..., None], 0, 255).astype(np.uint8))


def rgb(colour) -> tuple[int, int, int]:
    """A colour of the layout file, 0 to 1, a little brighter: ink on paper, not paint."""
    return tuple(round(255 * (0.12 + 0.88 * c)) for c in colour)


def shipping_label(item: dict) -> Image.Image:
    """An ordinary address label: sender, a barcode, a parcel number. Nothing the robot reads."""
    w, h = (pixels(v) for v in LABEL)
    image = Image.new("RGB", (w, h), (250, 250, 247))
    draw = ImageDraw.Draw(image)
    ink, edge = (35, 35, 35), pixels(0.0028)
    big, small = (ImageFont.load_default(size=pixels(v)) for v in (0.0048, 0.0034))
    draw.text((edge, pixels(0.0022)), "VR LOGISTICS", fill=ink, font=big)
    draw.text((edge, pixels(0.0078)), "Warehouse 1, Dock 3", fill=ink, font=small)
    line = pixels(0.0126)
    draw.line((0, line, w, line), fill=ink, width=3)
    bars, x = np.random.default_rng(item["id"]), edge
    while x < w - edge:
        bar, gap = bars.integers(1, 4, 2) * pixels(0.0004)
        draw.rectangle((x, line + pixels(0.0022), min(x + bar, w - edge), h - pixels(0.0062)),
                       fill=ink)  # fmt: skip
        x += bar + gap
    draw.text((w / 2, h - pixels(0.0054)), f"VR 4071 {item['id']:04d} 26", fill=ink, font=small,
              anchor="ma")  # fmt: skip
    return image


def side(item: dict, size: tuple[float, float, float]) -> Image.Image:
    """One side of a box: tape all the way round, a label below it. All four look the same."""
    _, width, height = size
    image = cardboard(width, height, item["id"])
    draw = ImageDraw.Draw(image)
    w, h = image.size
    top, foot = (h - pixels(height - z) for z in (BAND[1], BAND[0]))
    draw.rectangle((0, foot, w, foot + pixels(0.0004)), fill=(140, 104, 68))  # its shadow
    draw.rectangle((0, top, w, foot), fill=rgb(item["colour"]))
    label = shipping_label(item)
    room = height - BAND[0] - CLEAR[0]
    if LABEL[1] > room - CLEAR[1]:  # a low box gets a smaller one
        share = (room - CLEAR[1]) / LABEL[1]
        label = label.resize((round(label.width * share), round(label.height * share)))
    label_foot = min(LABEL_FOOT, room - label.height / SCALE)
    left, up = round(0.36 * (w - label.width)), h - pixels(label_foot) - label.height
    corner = (left + 4, up + 5, left + label.width + 4, up + label.height + 5)
    draw.rectangle(corner, fill=(140, 104, 68))
    image.paste(label, (left, up))
    return image


def lid(item: dict, size: tuple[float, float, float]) -> Image.Image:
    """The top: two flaps under a strip of plain brown tape."""
    image = cardboard(size[0], size[1], item["id"] + 100)
    draw = ImageDraw.Draw(image, "RGBA")
    w, h = image.size
    draw.line((0, h / 2, w, h / 2), fill=(90, 62, 36, 255), width=pixels(0.0012))
    half = pixels(TAPE) / 2
    draw.rectangle((0, h / 2 - half, w, h / 2 + half), fill=(150, 108, 66, 150))
    return image
