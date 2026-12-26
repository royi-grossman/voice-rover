"""Draw the textures that only the large warehouse uses: lettering of the truck, docks and areas.

usage: python textures_large.py      (needs pillow and numpy)

The company, the number plate and the slogan are made up.
"""

from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

OUT = Path(__file__).resolve().parents[2] / "src/rover_gazebo/models/textures"
RNG = np.random.default_rng(5)
ASPHALT = (182, 182, 179)
YARD_X, YARD_Y, PIXELS = (0.3, 23.0), (-23.0, 21.0), 44  # as in build_outside.py; per metre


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


def cloud(shape, cell):
    """Smooth noise around 0 with features of `cell` pixels; repeats without a seam."""
    waves = np.fft.fftfreq(shape[0])[:, None] ** 2 + np.fft.fftfreq(shape[1])[None, :] ** 2
    blur = np.exp(-waves * (cell * 3.0) ** 2)
    field = np.real(np.fft.ifft2(np.fft.fft2(RNG.standard_normal(shape)) * blur))
    return field / field.std()


def ground():
    """Asphalt, also in the shade, and grass around the hall; the pictures repeat."""
    n = (512, 512)
    for name, colour, soft, fine in (
        ("asphalt", ASPHALT, 2.0, 11.0),
        ("grass", (150, 163, 112), 4.0, 15.0),
    ):
        value = soft * cloud(n, 40) + soft * cloud(n, 12) + fine * cloud(n, 0.7)
        picture = np.array(colour, np.float32) + value[..., None] * np.array((1, 1, 0.9))
        save(picture, name)
        if name == "asphalt":
            save(picture * (0.50, 0.53, 0.58), "asphalt_shade")


def yard():
    """The ground at the docks: a concrete apron, asphalt with patches, cracks and tyre marks."""
    size = tuple(round((v[1] - v[0]) * PIXELS) for v in (YARD_X, YARD_Y))
    shape = size[::-1]

    def px(x, y):
        return ((x - YARD_X[0]) * PIXELS, (YARD_Y[1] - y) * PIXELS)

    def layer(blur, paint):
        image = Image.new("L", size, 0)
        paint(ImageDraw.Draw(image))
        return np.asarray(image.filter(ImageFilter.GaussianBlur(blur)), np.float32)[..., None] / 255

    picture = np.empty((*shape, 3), np.float32)
    picture[:] = ASPHALT
    concrete = np.array((214, 212, 204), np.float32)
    apron = layer(0.6, lambda d: d.rectangle([*px(0.3, 21.0), *px(4.6, -23.0)], fill=255))
    picture = picture * (1 - apron) + concrete * apron
    joints = layer(0.7, lambda d: [
        d.line([px(0.3, y), px(4.6, y)], fill=200, width=2) for y in np.arange(-23, 21, 4.0)
    ] + [d.line([px(4.6, -23), px(4.6, 21)], fill=255, width=4)])  # fmt: skip
    # Asphalt laid later, darker and with straight edges.
    patches = layer(0.8, lambda d: [
        d.rectangle([*px(x, y + h), *px(x + w, y)], fill=255)
        for x, y, w, h in ((9.0, -2.4, 3.2, 2.0), (13.5, 7.0, 1.2, 9.0), (6.0, -19.0, 5.0, 1.4))
    ])  # fmt: skip

    def cracks(draw):
        for _ in range(16):
            x, y, turn = RNG.uniform(5, 22.5), RNG.uniform(-22, 20), RNG.uniform(0, 6.3)
            line = [px(x, y)]
            for _ in range(24):
                turn += RNG.normal(0, 0.45)
                x, y = x + 0.13 * np.cos(turn), y + 0.13 * np.sin(turn)
                line.append(px(x, y))
            draw.line(line, fill=230, width=2)

    def tyres(draw):
        for door in (-10.0, -4.0, 2.0):
            for _ in range(5):
                shift, bend = RNG.normal(0, 0.14), RNG.choice((-1, 1)) * RNG.uniform(3, 8)
                for side in (-1.0, 1.0):
                    path = []
                    for x in np.linspace(1.2, 22.8, 60):
                        far = max(0.0, (x - 11) / 11)
                        path.append(px(x, door + shift + side + bend * far**2))
                    draw.line(path, fill=int(RNG.uniform(70, 150)), width=round(0.28 * PIXELS))

    def stains(draw):
        for door in (-10.0, -4.0, 2.0):
            for _ in range(7):
                x, y = px(RNG.uniform(1.0, 9.5), door + RNG.normal(0, 0.7))
                r = RNG.uniform(3, 15)
                draw.ellipse(
                    [x - r, y - r * 0.8, x + r, y + r * 0.8], fill=int(RNG.uniform(90, 200))
                )

    broken = np.clip(0.55 + 0.35 * cloud(shape, 25), 0, 1)[..., None]
    picture *= 1 - 0.55 * joints
    picture *= 1 - 0.22 * patches
    picture *= 1 - 0.5 * layer(0.7, cracks) * (1 - apron)
    picture *= 1 - 0.42 * layer(3.0, tyres) * broken
    picture *= 1 - 0.4 * layer(3.5, stains)
    bays = layer(0.8, lambda d: [
        d.line([px(1.2, y), px(11.0, y)], fill=230, width=round(0.13 * PIXELS))
        for y in (-12.7, -7.0, -1.0, 5.0)
    ])  # fmt: skip
    paint = bays * np.clip(0.95 + 0.3 * cloud(shape, 6), 0, 1)[..., None]
    picture = picture * (1 - paint) + 246 * paint
    value = 2.5 * cloud(shape, 90) + 2.0 * cloud(shape, 20) + 8.0 * cloud(shape, 0.7)
    save(picture + value[..., None], "yard")


def sky():
    """A pale daylight sky for the dome: horizon at the bottom, thin clouds."""
    w, h = 2048, 512
    up = np.linspace(1, 0, h)[:, None, None]  # 0 at the horizon
    low, high = np.array((206, 217, 226), np.float32), np.array((108, 152, 201), np.float32)
    picture = low + (high - low) * up**0.6
    shape = (h, w)
    field = 0.6 * cloud(shape, 60) + 0.35 * cloud(shape, 22) + 0.2 * cloud(shape, 7)
    veil = np.clip(field * 0.35 + 0.12, 0, 1)[..., None] * np.clip(1.4 - up, 0.2, 1)
    picture = picture * (1 - 0.75 * veil) + 238 * 0.75 * veil
    save(picture, "sky")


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
    yard()
    sky()
    truck_side()
    plates()
    lettering()
