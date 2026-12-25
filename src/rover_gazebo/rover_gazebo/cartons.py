"""The look of the boxes the arm handles: cardboard, coloured tape, and a printed label.

The label carries the AprilTag. Everything is drawn here, the font is Pillow's built-in one.
"""

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

TAG = 0.056  # m, black border edge, what apriltag calls size
TAG_ABOVE_MIDDLE = 0.012  # m, middle of the tag above the middle of the box
LABEL = (0.072, 0.089)
HEADER = 0.010  # the coloured strip with the name of the box
TAPE = 0.030
SCALE = 8000  # pixels per metre
KRAFT = (186, 142, 96)


def pixels(metres: float) -> int:
    return round(metres * SCALE)


def tag(tag_id: int, size: int) -> Image.Image:
    """The black part of a 36h11 tag, 8 by 8 modules, as crisp as print."""
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    # OpenCV draws AprilTags rotated by half a turn relative to the AprilTag reference images.
    small = np.ascontiguousarray(np.rot90(cv2.aruco.drawMarker(dictionary, tag_id, 8), 2))
    return Image.fromarray(small).resize((size, size), Image.Resampling.NEAREST)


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


def side(item: dict, size: tuple[float, float, float]) -> Image.Image:
    """One side of a box with its label. All four look the same."""
    _, width, height = size
    image = cardboard(width, height, item["id"])
    draw = ImageDraw.Draw(image)
    w, h = image.size
    lw, lh = pixels(LABEL[0]), pixels(LABEL[1])
    middle = h / 2 - pixels(TAG_ABOVE_MIDDLE)  # of the tag, from the top of the picture
    edge = pixels(TAG)
    quiet = edge // 8
    top = round(middle - edge / 2 - quiet - pixels(HEADER))
    left = (w - lw) // 2
    draw.rectangle((left + 4, top + 5, left + lw + 5, top + lh + 6), fill=(140, 104, 68))
    draw.rectangle((left, top, left + lw, top + lh), fill=(250, 250, 247))
    draw.rectangle((left, top, left + lw, top + pixels(HEADER)), fill=rgb(item["colour"]))
    name = item["name"].removesuffix(" box").upper()
    draw.text((w / 2, top + pixels(HEADER) / 2), name, fill="white", anchor="mm",
              font=ImageFont.load_default(size=pixels(0.0082)))  # fmt: skip
    image.paste(tag(item["id"], edge), (round((w - edge) / 2), round(middle - edge / 2)))
    foot = round(middle + edge / 2 + quiet)
    draw.line((left + quiet, foot, left + lw - quiet, foot), fill=(60, 60, 60), width=6)
    small = ImageFont.load_default(size=pixels(0.0046))
    draw.text((left + quiet, foot + pixels(0.002)), "VR LOGISTICS", fill=(40, 40, 40), font=small)
    draw.text((left + lw - quiet, foot + pixels(0.002)), f"No. {item['id']}", fill=(40, 40, 40),
              font=small, anchor="ra")  # fmt: skip
    return image


def lid(item: dict, size: tuple[float, float, float]) -> Image.Image:
    """The top: two flaps under a strip of tape in the colour of the box."""
    image = cardboard(size[0], size[1], item["id"] + 100)
    draw = ImageDraw.Draw(image, "RGBA")
    w, h = image.size
    draw.line((0, h / 2, w, h / 2), fill=(90, 62, 36, 255), width=pixels(0.0012))
    half = pixels(TAPE) / 2
    draw.rectangle((0, h / 2 - half, w, h / 2 + half), fill=(*rgb(item["colour"]), 235))
    return image
