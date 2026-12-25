"""Draw the textures that only the large warehouse uses: lettering of the truck and the docks.

usage: python textures_large.py      (needs pillow and numpy)

The company, the number plate and the slogan are made up.
"""

from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

OUT = Path(__file__).resolve().parents[2] / "src/rover_gazebo/models/textures"
RNG = np.random.default_rng(5)


def font(px):
    return ImageFont.load_default(size=px)


def save(image, name, grime=0.0):
    """`grime` darkens the picture in soft patches, more towards its lower edge."""
    pixels = np.asarray(image, np.float32)
    if grime:
        small = Image.fromarray((RNG.random((9, 25)) * 255).astype(np.uint8))
        cloud = np.asarray(small.resize(image.size, Image.BICUBIC), np.float32)[..., None] / 255
        low = np.linspace(0.3, 1.0, image.height)[:, None, None]
        pixels = pixels * (1 - grime * cloud * low)
    Image.fromarray(pixels.clip(0, 255).astype(np.uint8)).save(
        OUT / f"{name}.jpg", quality=84, optimize=True
    )


def truck_side():
    image = Image.new("RGB", (1024, 416), (226, 228, 228))
    draw = ImageDraw.Draw(image)
    blue, orange = (34, 74, 128), (214, 112, 32)
    draw.polygon([(0, 330), (1024, 250), (1024, 416), (0, 416)], fill=blue)
    draw.polygon([(0, 306), (1024, 226), (1024, 240), (0, 320)], fill=orange)
    # The folded doors cover 1.3 m at the tail, which is the left or the right end.
    draw.text((232, 78), "VR", fill=orange, font=font(130))
    draw.text((406, 96), "LOGISTICS", fill=blue, font=font(80))
    draw.text((409, 182), "warehouse to warehouse", fill=(90, 98, 108), font=font(29))
    save(image, "truck_side", 0.16)


def plates():
    plate = Image.new("RGB", (256, 64), (232, 232, 226))
    draw = ImageDraw.Draw(plate)
    draw.rectangle([3, 3, 252, 60], outline=(20, 20, 20), width=3)
    draw.text((128, 32), "VR 2047", fill=(20, 20, 20), font=font(46), anchor="mm")
    save(plate, "plate_truck", 0.1)


if __name__ == "__main__":
    truck_side()
    plates()
