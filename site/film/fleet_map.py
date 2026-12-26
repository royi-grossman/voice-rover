"""Draw what two robots know while they share a narrow aisle, for the clip beside the film.

    python3 site/film/fleet_map.py out/fleet_film out/fleet_map.mp4 --start 40 --duration 40

Reads the map both start on and the bag of record_fleet.sh: where each robot believes it is, its
plan, whom it waits for and what is said. True positions are not read. The aisles are found by the
code that decides who may enter. Times count from the first line of poses.jsonl, as in film_render.
"""

import argparse
import bisect
import json
import math
import subprocess
import tarfile
from pathlib import Path

import cv2
import numpy as np
import rosbag2_py
import yaml
from PIL import Image, ImageDraw, ImageFont
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from rover_fleet.aisles import Aisles

HERE = Path(__file__).resolve().parent
MAP = HERE.parents[1] / "src/rover_fleet/maps/warehouse_large.tar.xz"
FLOOR, WALL, DARK, AISLE = (214, 217, 211), (79, 111, 208), (12, 16, 24), (242, 185, 15)
COLOURS = {"robot_1": (232, 96, 28), "robot_2": (20, 130, 140)}
NAMES = {"robot_1": "1", "robot_2": "2"}
VIEW = (-1.6, 7.6, 9.4, 23.0)  # of the map, metres: x and y from, x and y to
SPOKEN = 5.0  # s a sentence stays


def font(name: str, size: int) -> ImageFont.FreeTypeFont:
    return ImageFont.truetype(str(HERE.parent / "fonts" / f"{name}-normal.woff2"), size)


def load_map() -> tuple[np.ndarray, float, tuple]:
    with tarfile.open(MAP) as archive:
        info = yaml.safe_load(archive.extractfile("warehouse_large/map.yaml").read())
        data = archive.extractfile("warehouse_large/map.pgm").read()
    picture = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_UNCHANGED)[::-1]
    cells = np.full(picture.shape, -1, np.int8)
    cells[picture > 250], cells[picture < 5] = 0, 100
    return cells, info["resolution"], tuple(info["origin"][:2])


def read(bag: Path) -> dict[str, list]:
    """Per topic a list of (simulated seconds, value)."""
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
        rosbag2_py.ConverterOptions("cdr", "cdr"),
    )
    kinds = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    series: dict[str, list] = {}
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        msg = deserialize_message(data, kinds[topic])
        if topic.endswith("place_on_map"):
            p, q = msg.pose.position, msg.pose.orientation
            value = (p.x, p.y, 2 * math.atan2(q.z, q.w))
        elif topic.endswith("plan"):
            value = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        elif topic.endswith("status"):
            value = (msg.state in (1, 2), msg.detail)
        else:
            value = msg.data
        series.setdefault(topic, []).append((stamp * 1e-9, value))
    return series


def at(series: list, t: float):
    i = bisect.bisect_right(series, t, key=lambda item: item[0]) - 1
    return series[i][1] if i >= 0 else None


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--start", type=float, default=0.0)
    parser.add_argument("--duration", type=float, default=30.0)
    parser.add_argument("--fps", type=float, default=12.0, help="pictures per simulated second")
    parser.add_argument("--size", type=int, nargs=2, default=(720, 720))
    args = parser.parse_args()

    cells, cell, origin = load_map()
    aisles = Aisles(cells, cell, origin)
    series = read(args.recording / "bag")
    with (args.recording / "poses.jsonl").open() as poses:
        begin = json.loads(poses.readline())["t"] + args.start

    width, height = args.size
    top = 56  # for the heading, and as much again for what is said
    scale = min(width / (VIEW[2] - VIEW[0]), (height - 2 * top) / (VIEW[3] - VIEW[1]))
    left = (width - scale * (VIEW[2] - VIEW[0])) / 2

    def pixel(x: float, y: float) -> tuple[float, float]:
        return left + (x - VIEW[0]) * scale, height - top - (y - VIEW[1]) * scale

    ground = np.full((height, width, 3), DARK, np.uint8)
    ys, xs = np.mgrid[top : height - top, 0:width]
    columns = ((VIEW[0] + (xs - left) / scale - origin[0]) / cell).astype(int)
    rows = ((VIEW[1] + (height - top - ys) / scale - origin[1]) / cell).astype(int)
    inside = (rows >= 0) & (columns >= 0) & (rows < cells.shape[0]) & (columns < cells.shape[1])
    values = np.where(
        inside, cells[rows.clip(0, cells.shape[0] - 1), columns.clip(0, cells.shape[1] - 1)], -1
    )
    labels = np.where(
        inside,
        aisles.labels[rows.clip(0, cells.shape[0] - 1), columns.clip(0, cells.shape[1] - 1)],
        0,
    )
    picture = ground[top : height - top]
    picture[values == 0] = FLOOR
    shaded = (values == 0) & (labels > 0)
    picture[shaded] = (0.55 * np.array(FLOOR) + 0.45 * np.array(AISLE)).astype(np.uint8)
    picture[values == 100] = WALL
    ground = Image.fromarray(ground)
    heading, body, speech = (
        font("barlow-latin-600", 22),
        font("barlow-latin-600", 20),
        font("barlow-condensed-latin-600", 27),
    )

    encoder = subprocess.Popen(
        ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
         "-s", f"{width}x{height}", "-r", str(args.fps), "-i", "-", "-c:v", "libx264",
         "-crf", "14", "-pix_fmt", "yuv420p", str(args.out)],
        stdin=subprocess.PIPE,
    )  # fmt: skip
    said = series.get("/voice/say", [])
    for n in range(int(args.duration * args.fps)):
        t = begin + n / args.fps
        frame = ground.copy()
        draw = ImageDraw.Draw(frame)
        draw.text((16, 14), "What the robots know", font=heading, fill="white")
        for robot, colour in COLOURS.items():
            place = at(series[f"/{robot}/place_on_map"], t)
            driving, detail = at(series[f"/{robot}/mission/status"], t) or (False, "")
            if place is None:
                continue
            waits = "waiting" in detail
            plan = at(series.get(f"/{robot}/plan", []), t)
            if driving and not waits and plan:
                nearest = min(range(len(plan)), key=lambda i: math.dist(plan[i], place[:2]))
                points = [pixel(*place[:2]), *[pixel(*p) for p in plan[nearest + 1 :]]]
                if len(points) > 1:
                    draw.line(points, fill=colour, width=5, joint="curve")
            x, y = pixel(*place[:2])
            r = 0.42 * scale
            c, s = math.cos(place[2]), -math.sin(place[2])
            nose = [(x + r * (a * c - b * s), y + r * (a * s + b * c))
                    for a, b in ((1.7, 0), (0.7, 0.75), (0.7, -0.75))]  # fmt: skip
            draw.polygon(nose, fill=colour)
            draw.ellipse((x - r, y - r, x + r, y + r), fill=colour, outline="white", width=3)
            draw.text((x, y), NAMES[robot], font=body, fill="white", anchor="mm")
            if waits:
                draw.text((x + 1.6 * r, y), "waits", font=heading, fill=(22, 26, 40), anchor="lm")
        i = bisect.bisect_right(said, t, key=lambda item: item[0]) - 1
        if i >= 0 and t - said[i][0] < SPOKEN:
            draw.text((16, height - top / 2), said[i][1], font=speech, fill="white", anchor="lm")
        encoder.stdin.write(frame.tobytes())
    encoder.stdin.close()
    raise SystemExit(encoder.wait())


if __name__ == "__main__":
    main()
