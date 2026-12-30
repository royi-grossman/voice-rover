"""Makes a SYNTHETIC run to try the whole pipeline without the simulator.

    python py/synth.py <runDir> --stills <folder with P4b-*.png>

The bag carries a /video/synthetic marker: everything made from it is watermarked PLACEHOLDER.
"""

import argparse
import io
import json
import math
import random
from pathlib import Path

import yaml
from mcap_ros2.writer import Writer
from PIL import Image, ImageDraw

RATE = 22050
RTF = 0.8  # operator audio is paced in wall time, like the scenario does it


def definition(*parts):
    """The first part is the message itself, the others are (type name, fields) dependencies."""
    text = parts[0]
    for name, fields in parts[1:]:
        text += f"\n{'=' * 80}\nMSG: {name}\n{fields}"
    return text


TIME = ("builtin_interfaces/Time", "int32 sec\nuint32 nanosec")
HEADER = ("std_msgs/Header", "builtin_interfaces/Time stamp\nstring frame_id")
POINT = ("geometry_msgs/Point", "float64 x\nfloat64 y\nfloat64 z")
VECTOR = ("geometry_msgs/Vector3", "float64 x\nfloat64 y\nfloat64 z")
QUAT = ("geometry_msgs/Quaternion", "float64 x\nfloat64 y\nfloat64 z\nfloat64 w")
POSE = ("geometry_msgs/Pose", "geometry_msgs/Point position\ngeometry_msgs/Quaternion orientation")
TWIST = ("geometry_msgs/Twist", "geometry_msgs/Vector3 linear\ngeometry_msgs/Vector3 angular")
H = "std_msgs/Header header\n"

TYPES = {
    "rosgraph_msgs/msg/Clock": definition("builtin_interfaces/Time clock", TIME),
    "std_msgs/msg/String": "string data",
    "rover_interfaces/msg/AudioChunk": definition(
        H + "uint32 sample_rate\nbool last\nint16[] samples", HEADER, TIME
    ),
    "rover_interfaces/msg/VoiceCommand": definition(
        H + "string transcript\nuint8 action\nstring place\nfloat32 confidence", HEADER, TIME
    ),
    "rover_interfaces/msg/MissionStatus": definition(
        H + "uint8 state\nstring place\nfloat32 distance_remaining\nstring detail", HEADER, TIME
    ),
    "rover_interfaces/msg/PlaceArray": definition(
        H + "rover_interfaces/Place[] places",
        HEADER,
        TIME,
        (
            "rover_interfaces/Place",
            "string name\ngeometry_msgs/Pose pose\nuint8 source\nuint32 observations",
        ),
        POSE,
        POINT,
        QUAT,
    ),
    "nav_msgs/msg/Odometry": definition(
        H + "string child_frame_id\ngeometry_msgs/PoseWithCovariance pose\n"
        "geometry_msgs/TwistWithCovariance twist",
        HEADER,
        TIME,
        ("geometry_msgs/PoseWithCovariance", "geometry_msgs/Pose pose\nfloat64[36] covariance"),
        ("geometry_msgs/TwistWithCovariance", "geometry_msgs/Twist twist\nfloat64[36] covariance"),
        POSE,
        TWIST,
        POINT,
        QUAT,
        VECTOR,
    ),
    "tf2_msgs/msg/TFMessage": definition(
        "geometry_msgs/TransformStamped[] transforms",
        (
            "geometry_msgs/TransformStamped",
            H + "string child_frame_id\ngeometry_msgs/Transform transform",
        ),
        (
            "geometry_msgs/Transform",
            "geometry_msgs/Vector3 translation\ngeometry_msgs/Quaternion rotation",
        ),
        HEADER,
        TIME,
        VECTOR,
        QUAT,
    ),
    "sensor_msgs/msg/LaserScan": definition(
        H + "float32 angle_min\nfloat32 angle_max\nfloat32 angle_increment\n"
        "float32 time_increment\nfloat32 scan_time\nfloat32 range_min\nfloat32 range_max\n"
        "float32[] ranges\nfloat32[] intensities",
        HEADER,
        TIME,
    ),
    "sensor_msgs/msg/CompressedImage": definition(H + "string format\nuint8[] data", HEADER, TIME),
    "nav_msgs/msg/OccupancyGrid": definition(
        H + "nav_msgs/MapMetaData info\nint8[] data",
        HEADER,
        TIME,
        (
            "nav_msgs/MapMetaData",
            "builtin_interfaces/Time map_load_time\nfloat32 resolution\nuint32 width\n"
            "uint32 height\ngeometry_msgs/Pose origin",
        ),
        POSE,
        POINT,
        QUAT,
    ),
    "nav_msgs/msg/Path": definition(
        H + "geometry_msgs/PoseStamped[] poses",
        ("geometry_msgs/PoseStamped", H + "geometry_msgs/Pose pose"),
        HEADER,
        TIME,
        POSE,
        POINT,
        QUAT,
    ),
    "apriltag_msgs/msg/AprilTagDetectionArray": definition(
        H + "apriltag_msgs/AprilTagDetection[] detections",
        HEADER,
        TIME,
        ("apriltag_msgs/AprilTagDetection", "int32 id\napriltag_msgs/Point[4] corners"),
        ("apriltag_msgs/Point", "float64 x\nfloat64 y"),
    ),
}


class Bag:
    def __init__(self, stream):
        self.writer = Writer(stream)
        self.schemas = {}
        self.items = []

    def add(self, t, topic, kind, message):
        self.items.append((t, topic, kind, message))

    def close(self):
        for t, topic, kind, message in sorted(self.items, key=lambda i: i[0]):
            if kind not in self.schemas:
                self.schemas[kind] = self.writer.register_msgdef(kind, TYPES[kind])
            stamp = int(t * 1e9)
            self.writer.write_message(
                topic=topic, schema=self.schemas[kind], message=message,
                log_time=stamp, publish_time=stamp,
            )  # fmt: skip
        self.writer.finish()


def header(t, frame="map"):
    return {"stamp": {"sec": int(t), "nanosec": int(t % 1 * 1e9)}, "frame_id": frame}


def quat(yaw):
    return {"x": 0.0, "y": 0.0, "z": math.sin(yaw / 2), "w": math.cos(yaw / 2)}


def pose(x, y, yaw=0.0):
    return {"position": {"x": x, "y": y, "z": 0.0}, "orientation": quat(yaw)}


def babble(seconds, pitch, seed):
    """Syllable-like bursts: clearly not speech, but timed and levelled like it."""
    rng = random.Random(seed)
    out = [0] * int(seconds * RATE)
    i, phase = 0, 0.0
    while i < len(out):
        n = int(rng.uniform(0.09, 0.2) * RATE)
        f = pitch * rng.uniform(0.85, 1.25)
        for k in range(min(n, len(out) - i)):
            env = math.sin(math.pi * k / n) ** 0.7
            phase += math.tau * f / RATE
            wave = math.sin(phase) + 0.4 * math.sin(2 * phase) + 0.15 * math.sin(3 * phase)
            out[i + k] = int(5200 * env * wave)
        i += n + int(rng.uniform(0.02, 0.06) * RATE)
    return out


def segments(layout):
    w, h = layout["size"]
    lines = [
        ((-w / 2, -h / 2), (w / 2, -h / 2)), ((w / 2, -h / 2), (w / 2, h / 2)),
        ((w / 2, h / 2), (-w / 2, h / 2)), ((-w / 2, h / 2), (-w / 2, -h / 2)),
    ]  # fmt: skip
    for box in layout["walls"] + layout["racks"]:
        x, y, yaw = box["pose"]
        sx, sy = box["size"][0] / 2, box["size"][1] / 2
        c, s = math.cos(yaw), math.sin(yaw)
        corners = [
            (x + c * a - s * b, y + s * a + c * b)
            for a, b in ((-sx, -sy), (sx, -sy), (sx, sy), (-sx, sy))
        ]
        lines += list(zip(corners, corners[1:] + corners[:1], strict=True))
    return lines


def cast(lines, x, y, angle, limit=8.0):
    dx, dy = math.cos(angle), math.sin(angle)
    best = math.inf
    for (ax, ay), (bx, by) in lines:
        ex, ey = bx - ax, by - ay
        det = ex * dy - ey * dx
        if abs(det) < 1e-9:
            continue
        r = (ex * (ay - y) - ey * (ax - x)) / det
        u = (dx * (ay - y) - dy * (ax - x)) / det
        if 0 < r < best and 0 <= u <= 1:
            best = r
    return best if best <= limit else math.inf


# The drive: (sim time, x, y) keyframes in the world frame, straight lines in between.
DRIVE = [
    (0, -10.5, -5.5), (9, -10.5, -5.5), (13, -8.6, -4.7), (19, -6.2, -4.1), (24, -3.6, -4.6),
    (30, -2.5, -2.4), (40, -2.5, 4.6), (48, -2.5, 6.4), (60, 3.4, 6.2), (72, 6.6, 4.8),
    (84, 6.9, -1.6), (94, 3.2, -2.6), (101, 1.2, -5.9), (112, 7.4, -4.2), (124, 10.9, -3.5),
    (140, 10.9, -3.5), (152, 6.6, -2.4), (156, 5.0, -3.2), (156.4, 4.85, -3.28),
    (166, 4.85, -3.28), (176, -2.6, -4.4), (182, -6.2, -4.1), (188, -8.6, -4.8),
    (193, -10.5, -5.5), (200, -10.5, -5.5),
]  # fmt: skip
END = 200.0


def robot_at(t):
    for (t0, x0, y0), (t1, x1, y1) in zip(DRIVE, DRIVE[1:], strict=False):
        if t0 <= t <= t1:
            k = (t - t0) / (t1 - t0)
            return x0 + (x1 - x0) * k, y0 + (y1 - y0) * k
    return DRIVE[-1][1], DRIVE[-1][2]


def yaws():
    """Heading at 20 Hz, turning smoothly towards the direction of travel."""
    out, yaw = [], 0.0
    for i in range(int(END * 20) + 1):
        t = i / 20
        (x0, y0), (x1, y1) = robot_at(t), robot_at(min(t + 0.4, END))
        if math.dist((x0, y0), (x1, y1)) > 0.02:
            turn = math.remainder(math.atan2(y1 - y0, x1 - x0) - yaw, math.tau)
            yaw += max(-0.09, min(0.09, turn))
        out.append(yaw)
    return out


def ping_pong(route, speed, t):
    (ax, ay), (bx, by) = route
    length = math.dist((ax, ay), (bx, by))
    s = (speed * t) % (2 * length)
    k, back = (s / length, False) if s <= length else (2 - s / length, True)
    yaw = math.atan2(by - ay, bx - ax) + (math.pi if back else 0)
    return ax + (bx - ax) * k, ay + (by - ay) * k, yaw


def camera_frames(stills: Path | None):
    """640x480 frames: slow drift over the stills, labelled as placeholder."""
    bases = []
    for name in ("P4b-aisle.png", "P4b-chase.png"):
        if stills and (stills / name).exists():
            bases.append(Image.open(stills / name).convert("RGB").crop((240, 0, 1680, 1080)))
    if not bases:
        bases = [Image.new("RGB", (1440, 1080), (60, 70, 82))]
    cache = {}

    def frame(t):
        step = int(t * 2) % 16
        which = int(t / 25) % len(bases)
        if (which, step) not in cache:
            margin = 60 - step * 3
            image = bases[which].crop((margin, margin, 1440 - margin, 1080 - margin))
            image = image.resize((640, 480))
            draw = ImageDraw.Draw(image)
            draw.rectangle((0, 450, 250, 480), fill=(0, 0, 0))
            draw.text((8, 458), "PLACEHOLDER ROBOT CAMERA", fill=(255, 255, 255))
            buffer = io.BytesIO()
            image.save(buffer, "JPEG", quality=85)
            cache[(which, step)] = buffer.getvalue()
        return cache[(which, step)]

    return frame


def make(run: Path, layout: dict, stills: Path | None) -> None:
    run.mkdir(parents=True, exist_ok=True)
    start = layout["start"]
    lines = segments(layout)
    heading = yaws()
    res, width, height = 0.1, 250, 170
    ox, oy = -12.5 - start["x"], -8.5 - start["y"]  # map frame origin is the start pose
    grid = [-1] * (width * height)
    picture = camera_frames(stills)
    signs = {s["name"]: s for s in layout["signs"]}

    def mark(wx, wy, value):
        i = int((wx - start["x"] - ox) / res)
        j = int((wy - start["y"] - oy) / res)
        if 0 <= i < width and 0 <= j < height and (value == 100 or grid[j * width + i] != 100):
            grid[j * width + i] = value

    with (run / "run.mcap").open("wb") as stream, (run / "state.jsonl").open("w") as state:
        bag = Bag(stream)
        bag.add(0.0, "/video/synthetic", "std_msgs/msg/String", {"data": "placeholder"})
        identity = {"x": 0.0, "y": 0.0, "z": 0.0}
        bag.add(0.0, "/tf_static", "tf2_msgs/msg/TFMessage", {"transforms": [{
            "header": header(0, "base_footprint"), "child_frame_id": "lidar_link",
            "transform": {"translation": {**identity, "z": 0.26}, "rotation": quat(0)},
        }]})  # fmt: skip
        travelled = []
        for i in range(int(END * 20) + 1):
            t = i / 20
            bag.add(t, "/clock", "rosgraph_msgs/msg/Clock", {"clock": header(t)["stamp"]})
            x, y = robot_at(t)
            yaw = heading[i]
            mx, my = x - start["x"], y - start["y"]
            travelled.append((mx, my))
            bag.add(t, "/tf", "tf2_msgs/msg/TFMessage", {"transforms": [
                {
                    "header": header(t, "map"), "child_frame_id": "odom",
                    "transform": {"translation": identity, "rotation": quat(0)},
                },
                {
                    "header": header(t, "odom"), "child_frame_id": "base_footprint",
                    "transform": {
                        "translation": {"x": mx, "y": my, "z": 0.0}, "rotation": quat(yaw)
                    },
                },
            ]})  # fmt: skip
            nx, ny = robot_at(min(t + 0.05, END))
            speed = math.dist((x, y), (nx, ny)) / 0.05
            turn = (heading[min(i + 1, len(heading) - 1)] - yaw) / 0.05 if speed > 0.01 else 0.0
            bag.add(t, "/odometry/filtered", "nav_msgs/msg/Odometry", {
                "header": header(t, "odom"), "child_frame_id": "base_footprint",
                "pose": {"pose": pose(mx, my, yaw), "covariance": [0.0] * 36},
                "twist": {
                    "twist": {
                        "linear": {**identity, "x": speed}, "angular": {**identity, "z": turn}
                    },
                    "covariance": [0.0] * 36,
                },
            })  # fmt: skip
            poses = {"rover": [x, y, 0.01, yaw]}
            for person in layout["people"]:
                px, py, pyaw = ping_pong(person["route"], person["speed"], t)
                poses[person["name"]] = [px, py, 0.85, pyaw]
            state.write(json.dumps({"t": t, "poses": poses}) + "\n")
            if i % 4 == 0:  # 5 Hz lidar
                ranges = [cast(lines, x, y, yaw + k * math.tau / 270) for k in range(270)]
                bag.add(t, "/scan", "sensor_msgs/msg/LaserScan", {
                    "header": header(t, "lidar_link"), "angle_min": 0.0, "angle_max": math.tau,
                    "angle_increment": math.tau / 270, "time_increment": 0.0, "scan_time": 0.2,
                    "range_min": 0.1, "range_max": 8.0, "ranges": ranges, "intensities": [],
                })  # fmt: skip
                for k, r in enumerate(ranges):
                    a = yaw + k * math.tau / 270
                    reach = min(r, 8.0)
                    for step in range(int(reach / res)):
                        mark(x + step * res * math.cos(a), y + step * res * math.sin(a), 0)
                    if math.isfinite(r):
                        mark(x + (r + 0.02) * math.cos(a), y + (r + 0.02) * math.sin(a), 100)
            if i % 20 == 0:
                bag.add(t, "/map", "nav_msgs/msg/OccupancyGrid", {
                    "header": header(t),
                    "info": {
                        "map_load_time": header(0)["stamp"], "resolution": res, "width": width,
                        "height": height, "origin": pose(ox, oy),
                    },
                    "data": list(grid),
                })  # fmt: skip
            if i % 10 == 0:
                bag.add(t, "/camera/image_raw/compressed", "sensor_msgs/msg/CompressedImage", {
                    "header": header(t, "camera"), "format": "jpeg", "data": picture(t),
                })  # fmt: skip

        def mission(t, state_, place="", distance=0.0):
            bag.add(t, "/mission/status", "rover_interfaces/msg/MissionStatus", {
                "header": header(t), "state": state_, "place": place,
                "distance_remaining": distance, "detail": "",
            })  # fmt: skip

        def sound(t, topic, pcm, paced):
            step = RATE // 10
            for n, at in enumerate(range(0, len(pcm), step)):
                when = t + n * 0.1 * (RTF if paced else 0.02)
                bag.add(when, topic, "rover_interfaces/msg/AudioChunk", {
                    "header": header(when, ""), "sample_rate": RATE,
                    "last": at + step >= len(pcm), "samples": pcm[at : at + step],
                })  # fmt: skip

        def user(t, text, action, place, seconds, seed):
            silence = [0] * (RATE // 5)
            sound(t, "/voice/audio_in", silence + babble(seconds, 120, seed) + silence * 3, True)
            heard = t + (seconds + 0.5) * RTF
            bag.add(heard, "/voice/transcript", "std_msgs/msg/String", {"data": text})
            bag.add(heard + 0.05, "/voice/command", "rover_interfaces/msg/VoiceCommand", {
                "header": header(heard), "transcript": text, "action": action, "place": place,
                "confidence": 0.93,
            })  # fmt: skip

        def robot(t, text, seed):
            bag.add(t - 0.3, "/voice/say", "std_msgs/msg/String", {"data": text})
            sound(t, "/voice/audio_out", babble(0.3 + len(text) * 0.055, 190, seed), False)

        def places(t, names):
            entries = [{"name": "home", "pose": pose(0, 0), "source": 2, "observations": 1}]
            for name in names:
                sx, sy, syaw = signs[name]["pose"]  # the yaw points away from the wall
                entries.append({
                    "name": name, "source": 0, "observations": 3,
                    "pose": pose(
                        sx + 0.8 * math.cos(syaw) - start["x"],
                        sy + 0.8 * math.sin(syaw) - start["y"],
                    ),
                })  # fmt: skip
            bag.add(t, "/places", "rover_interfaces/msg/PlaceArray", {
                "header": header(t), "places": entries,
            })  # fmt: skip

        def plan(t, t_from, t_to):
            points = [robot_at(t_from + (t_to - t_from) * k / 60) for k in range(61)]
            bag.add(t, "/plan", "nav_msgs/msg/Path", {
                "header": header(t),
                "poses": [
                    {"header": header(t), "pose": pose(x - start["x"], y - start["y"])}
                    for x, y in points
                ],
            })  # fmt: skip

        places(0.5, [])
        mission(0.5, 0)
        user(4.0, "Go to area C.", 1, "area c", 1.5, 1)
        robot(6.4, "I haven't seen area C yet. I'll look for it.", 2)
        mission(9.0, 2, "area c")
        places(44, ["area a"])
        robot(44.4, "I found area A.", 3)
        places(104, ["area a", "area b"])
        robot(104.4, "I found area B.", 4)
        places(116, ["area a", "area b", "area c"])
        robot(116.4, "I found area C.", 5)
        mission(117, 1, "area c", 3.6)
        plan(117.2, 117, 124)
        for t in (k / 10 for k in range(1130, 1220)):
            bag.add(t, "/detections", "apriltag_msgs/msg/AprilTagDetectionArray", {
                "header": header(t, "camera"),
                "detections": [{"id": 3, "corners": [
                    {"x": 350.0, "y": 170.0}, {"x": 420.0, "y": 170.0},
                    {"x": 420.0, "y": 240.0}, {"x": 350.0, "y": 240.0},
                ]}],
            })  # fmt: skip
        mission(124.3, 4, "area c")
        robot(124.8, "I've arrived at area C.", 6)
        user(138.0, "Go to area A.", 1, "area a", 1.3, 7)
        mission(139.8, 1, "area a", 19.0)
        plan(139.9, 140, 176)
        robot(140.2, "Going to area A.", 8)
        user(155.3, "Stop.", 3, "", 0.6, 9)
        mission(156.2, 0)
        robot(157.0, "Stopping.", 10)
        user(163.0, "Go back home.", 9, "", 1.2, 11)
        mission(165.0, 1, "home", 16.0)
        plan(165.2, 166, 193)
        robot(165.4, "Going back to where I started.", 12)
        mission(193.4, 4, "home")
        robot(194.0, "I'm back where I started.", 13)
        bag.close()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--stills", type=Path)
    default = Path(__file__).parents[2] / "src/rover_gazebo/config/warehouse.yaml"
    parser.add_argument("--layout", type=Path, default=default)
    args = parser.parse_args()
    make(args.run, yaml.safe_load(args.layout.read_text(encoding="utf-8")), args.stills)
    if args.stills:
        for name in ("chase", "overview", "aisle"):
            source = args.stills / f"P4b-{name}.png"
            if source.exists():
                (args.run / "stills").mkdir(exist_ok=True)
                (args.run / "stills" / f"{name}.png").write_bytes(source.read_bytes())


if __name__ == "__main__":
    main()
