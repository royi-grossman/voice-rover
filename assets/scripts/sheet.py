"""Helpers for render.py that need pillow (and, for signs, opencv).

usage: python sheet.py signs <out dir>    tag textures for the preview, drawn by world_gen itself
       python sheet.py compose <out dir> <png>
"""

import sys
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).parent))
import yaml_lite  # noqa: E402

out = Path(sys.argv[2])
if sys.argv[1] == "signs":
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src/rover_gazebo"))
    import cv2

    from rover_gazebo.world_gen import sign_image

    if not hasattr(cv2.aruco, "drawMarker"):  # renamed after the version ROS ships
        cv2.aruco.drawMarker = cv2.aruco.generateImageMarker

    (out / "signs").mkdir(parents=True, exist_ok=True)
    for sign in yaml_lite.signs():
        image = sign_image(sign["id"], sign["label"])
        image.save(out / "signs" / f"sign_{sign['id']}.png")
        image.save(out / "signs" / f"sign_{sign['id']}.jpg", quality=95)
else:
    files = sorted((out / "thumbs").glob("*.png"))
    columns, cell = 6, 300
    sheet = Image.new("RGB", (columns * cell, -(-len(files) // columns) * cell), (40, 42, 46))
    draw = ImageDraw.Draw(sheet)
    for i, path in enumerate(files):
        x, y = i % columns * cell, i // columns * cell
        sheet.paste(Image.open(path).convert("RGB").resize((cell, cell)), (x, y))
        draw.rectangle([x, y, x + cell, y + 20], fill=(24, 26, 30))
        draw.text((x + 6, y + 3), path.stem, fill=(235, 235, 235), font=ImageFont.load_default(13))
    sheet.save(sys.argv[3], quality=86)
    print(sys.argv[3], sheet.size)
