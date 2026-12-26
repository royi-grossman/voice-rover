"""Turn the recording of record.sh into what the page shows: run.js, maps.png and report.js.

    python3 site/film/extract.py out/film site/run --start 5 --duration 115 --speed 6

Everything comes from topics the robot itself publishes. True poses are not read here. Times are
simulated seconds from --start, which counts from the first line of poses.jsonl, as in
film_render.
"""

import argparse
import bisect
import json
import math
import re
from pathlib import Path

import numpy as np
import rosbag2_py
from PIL import Image
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

STATES = {
    0: "idle", 1: "driving", 2: "exploring", 3: "paused", 4: "arrived", 5: "failed", 6: "docking",
    7: "charging", 8: "undocking", 9: "following", 20: "handling",
}  # fmt: skip
COLUMNS = 8
MAX_MAPS = 96
UNKNOWN, FREE, WALL = 0, 1, 2


def read(bag: Path):
    """Every message of the bag as (topic, simulated seconds, message)."""
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
        rosbag2_py.ConverterOptions("cdr", "cdr"),
    )
    kinds = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    skip = ("/camera/image_raw/compressed", "/voice/audio_in", "/voice/audio_out")
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if topic not in skip:
            yield topic, stamp * 1e-9, deserialize_message(data, kinds[topic])


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def compose(a, b) -> tuple[float, float, float]:
    """Pose b, given in the frame a."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def thin(points, distance: float) -> list:
    kept = points[:1]
    for p in points[1:]:
        if math.dist(p, kept[-1]) >= distance:
            kept.append(p)
    if len(points) > 1 and kept[-1] != points[-1]:
        kept.append(points[-1])
    return kept


def flat(points) -> list[float]:
    return [round(v, 2) for p in points for v in p]


def collect(bag: Path, begin: float, end: float) -> dict:
    run = {k: [] for k in ("robot", "plans", "people", "scans", "talk", "status")}
    grids, places = [], []
    to_odom, last_robot, last_scan, last_people = None, -1.0, -1.0, -1.0
    before = {}  # the newest state from before the beginning

    for topic, stamp, msg in read(bag):
        t = round(stamp - begin, 2)
        if stamp > end:
            continue
        early = t < 0
        if topic == "/tf":
            for item in msg.transforms:
                move, turn = item.transform.translation, item.transform.rotation
                pose = (move.x, move.y, yaw_of(turn))
                if item.child_frame_id == "odom":
                    to_odom = pose
                elif item.child_frame_id == "base_footprint" and to_odom:
                    if not early and t - last_robot >= 0.1:
                        last_robot = t
                        x, y, yaw = compose(to_odom, pose)
                        run["robot"].append([t, round(x, 3), round(y, 3), round(yaw, 3)])
        elif topic == "/map":
            grids.append((max(t, 0.0), msg))
            if early:
                grids = grids[-1:]
        elif topic == "/places":
            entry = [
                [p.name, *flat([(p.pose.position.x, p.pose.position.y)]),
                 round(yaw_of(p.pose.orientation), 2), round(p.sign_distance, 2)]
                for p in msg.places
            ]  # fmt: skip
            names = [p[0] for p in entry]
            if not places or names != [p[0] for p in places[-1][1]] or t - places[-1][0] > 5:
                places.append([max(t, 0.0), entry])
        elif topic == "/mission/status":
            entry = [max(t, 0.0), STATES.get(msg.state, "?"), msg.place]
            if early:
                before["status"] = entry
            elif not run["status"] or run["status"][-1][1:] != entry[1:]:
                run["status"].append(entry)
        elif early:
            continue
        elif topic == "/plan":
            points = thin([(p.pose.position.x, p.pose.position.y) for p in msg.poses], 0.25)
            run["plans"].append([t, flat(points)])
        elif topic == "/people/tracks" and t - last_people >= 0.2:
            last_people = t
            run["people"].append(
                [t, [[p.id, *flat([(p.pose.pose.position.x, p.pose.pose.position.y)]),
                      round(p.unseen, 1)] for p in msg.people]]
            )  # fmt: skip
        elif topic == "/scan" and t - last_scan >= 0.5 and run["robot"]:
            last_scan = t
            step = max(1, len(msg.ranges) // 180)
            ranges = [
                round(r * 100) if msg.range_min < r < msg.range_max else 0
                for r in msg.ranges[::step]
            ]
            run["scans"].append([t, ranges])
            run["scan"] = [round(msg.angle_min, 4), round(msg.angle_increment * step, 5)]
        elif topic == "/voice/transcript":
            run["talk"].append([t, "heard", msg.data])
        elif topic == "/voice/say":
            run["talk"].append([t, "robot", msg.data])
    if "status" in before:
        run["status"].insert(0, before["status"])
    return {**run, "places": places, "grids": grids}


def sheet(grids: list, margin: float = 0.6) -> tuple[Image.Image, dict]:
    """All maps side by side in one picture, cut to the same piece of floor."""
    if len(grids) > MAX_MAPS:
        chosen = np.linspace(0, len(grids) - 1, MAX_MAPS).round().astype(int)
        grids = [grids[i] for i in chosen]
    cell = grids[0][1].info.resolution
    low, high = np.array([np.inf, np.inf]), -np.array([np.inf, np.inf])
    for _, grid in grids:
        known = np.array(grid.data, dtype=np.int8).reshape(grid.info.height, grid.info.width) >= 0
        rows, columns = np.nonzero(known)
        origin = np.array([grid.info.origin.position.x, grid.info.origin.position.y])
        low = np.minimum(low, origin + np.array([columns.min(), rows.min()]) * cell)
        high = np.maximum(high, origin + np.array([columns.max() + 1, rows.max() + 1]) * cell)
    low, high = low - margin, high + margin
    width, height = (np.ceil((high - low) / cell)).astype(int)
    lines = math.ceil(len(grids) / COLUMNS)
    out = np.zeros((lines * height, COLUMNS * width), dtype=np.uint8)
    for n, (_, grid) in enumerate(grids):
        data = np.array(grid.data, dtype=np.int8).reshape(grid.info.height, grid.info.width)
        cells = np.where(data < 0, UNKNOWN, np.where(data >= 50, WALL, FREE)).astype(np.uint8)
        dx = round((grid.info.origin.position.x - low[0]) / cell)
        dy = round((grid.info.origin.position.y - low[1]) / cell)
        tile = np.zeros((height, width), dtype=np.uint8)
        x0, y0 = max(dx, 0), max(dy, 0)
        x1, y1 = min(dx + data.shape[1], width), min(dy + data.shape[0], height)
        tile[y0:y1, x0:x1] = cells[y0 - dy : y1 - dy, x0 - dx : x1 - dx]
        r, c = divmod(n, COLUMNS)
        out[r * height : (r + 1) * height, c * width : (c + 1) * width] = tile[::-1]
    image = Image.fromarray(out, mode="P")
    image.putpalette([0, 0, 0, 214, 217, 211, 79, 111, 208])
    info = {
        "times": [t for t, _ in grids],
        "columns": COLUMNS,
        "width": int(width),
        "height": int(height),
        "cell": round(cell, 4),
        "left": round(float(low[0]), 3),
        "bottom": round(float(low[1]), 3),
        # Floor the robot knows at that time, square metres.
        "area": [
            round(float((np.array(g.data, dtype=np.int8) >= 0).sum()) * cell * cell)
            for _, g in grids
        ],
    }
    return image, info


def marks(talk: list) -> list:
    """The moments one can jump to: the order, and every sign the robot says it has found."""
    found = [[0.0, "order"]]
    for t, who, text in talk:
        name = re.search(r"\bfound (?:area )?(.+?)\.", text, re.IGNORECASE)
        if who == "robot" and name:
            found.append(
                [t, f"finds {name[1].removesuffix(' station').replace('charging', 'charger')}"]
            )
    return found


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--start", type=float, default=0.0)
    parser.add_argument("--duration", type=float, default=1e9)
    parser.add_argument("--speed", type=float, default=1.0, help="of the film, times real time")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    with (args.recording / "poses.jsonl").open() as poses:
        begin = json.loads(poses.readline())["t"] + args.start
    run = collect(args.recording / "bag", begin, begin + args.duration)
    grids = run.pop("grids")
    image, run["map"] = sheet(grids)
    image.save(args.out / "maps.png", transparency=0, optimize=True)
    run["seconds"], run["speed"] = run["robot"][-1][0], args.speed
    run["marks"] = marks(run["talk"])

    # A plan is over when the robot is no longer driving.
    changes = [s[0] for s in run["status"]]
    for plan in run["plans"]:
        plan.append(run["status"][max(0, bisect.bisect_right(changes, plan[0]) - 1)][1])
    (args.out / "run.js").write_text(
        "// Made by site/film/extract.py from a recorded run.\nwindow.RUN = "
        + json.dumps(run, separators=(",", ":"))
        + ";\n"
    )
    report = json.loads((args.recording / "scenario/report.json").read_text())
    (args.out / "report.js").write_text(
        "// What the benchmark judged, unchanged: report.json of the same run.\nwindow.REPORT = "
        + json.dumps(report, indent=1)
        + ";\n"
    )
    print(f"{run['seconds']} s, {len(grids)} maps, sheet {image.size}")
    for line in run["talk"]:
        print(*line)


if __name__ == "__main__":
    main()
