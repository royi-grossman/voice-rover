"""Draw the textures that only the large warehouse uses: lettering of the truck, docks and areas.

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


def ground():
    """Asphalt and grass around the hall, 4 m of each; the pictures repeat without a seam."""
    n = 512
    waves = np.fft.fftfreq(n)[:, None] ** 2 + np.fft.fftfreq(n)[None, :] ** 2

    def cloud(cell):
        blur = np.exp(-waves * (cell * 3.0) ** 2)
        field = np.real(np.fft.ifft2(np.fft.fft2(RNG.standard_normal((n, n))) * blur))
        return field / field.std()

    for name, colour, soft, fine in (
        ("asphalt", (74, 75, 77), 3.0, 9.0),
        ("grass", (72, 78, 56), 2.0, 12.0),
    ):
        value = soft * cloud(40) + 0.6 * soft * cloud(12) + fine * cloud(0.7)
        picture = np.array(colour, np.float32) + value[..., None] * np.array((1, 1, 0.9))
        save(picture, name)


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


def lettering():
    """More letters and door plates in the style of more_textures.py and textures.py."""
    names = [(f"wall_{c.lower()}", c, 250, (38, 66, 112), (226, 228, 226)) for c in "EFGH"]
    for name, text, px, back, ink in names:
        image = Image.new("RGB", (320, 320), back)
        ImageDraw.Draw(image).text((160, 160), text, fill=ink, font=font(px), anchor="mm")
        save(image, name, 0.12)
    for n in (2, 3):
        plate = Image.open(OUT / "plate_dock.jpg").convert("RGB")
        draw = ImageDraw.Draw(plate)
        w, h = plate.size
        yellow = plate.getpixel((w // 2, round(h * 0.12)))
        draw.rectangle([w * 0.14, h * 0.14, w * 0.86, h * 0.86], fill=yellow)
        for text, y, px in (("DOCK", 0.33, 0.25), (f"0{n}", 0.67, 0.36)):
            draw.text((w / 2, h * y), text, fill=(24, 24, 22), font=font(w * px), anchor="mm")
        save(plate, f"plate_dock_{n}")


if __name__ == "__main__":
    ground()
    truck_side()
    plates()
    lettering()
