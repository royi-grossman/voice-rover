"""How well the arm's boxes are recognised, against ground truth, without driving.

ros2 run rover_benchmark box_check --out out/box_check
ros2 run rover_benchmark box_check --hall 3 --out out/box_check_hall
Puts a still copy of the robot's two cameras in front of the table and beside boxes on the floor,
looking down as they do for the arm, at 0.5 to 1.7 m and all angles. Compares what rover_arm makes
of the pictures with where the simulator put the boxes. A box counts as
right within 1.5 cm and 5 degrees.
With --hall it looks from places all over the hall in eight directions instead, and counts what is
taken for a box without being one.
"""

import argparse
import json
import math
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.image_pb2 import Image
from gz.msgs10.pose_pb2 import Pose
from gz.transport13 import Node

from rover_arm import boxes, vision
from rover_gazebo import layout as layout_lib
from rover_gazebo import world_gen
from rover_gazebo.pose_feed import PoseFeed

# Of the camera when its head looks "down": the axis is 1.15 m high, the lenses 27 mm before it.
PITCH = math.radians(40)
HEIGHT = 1.15 - 0.027 * math.sin(PITCH)
COLOUR = (1.92, 1024, 640, 0.05, 30.0)  # field of view, width, height, near, far
DEPTH = (1.92, 240, 150, 0.15, 5.0)
AWAY = 8.0  # m along x: where boxes wait that are not needed
NEAR, TURNED = 0.015, 5.0  # m, degrees
PICTURES = 8
ROOM = 0.45  # m between the camera and the nearest thing, when looking round
SET_POSE = "/world/warehouse/set_pose"


def sensor(name: str, kind: str, optics) -> str:
    fov, width, height, near, far = optics
    noise = "<noise><type>gaussian</type><stddev>0.007</stddev></noise>" if kind == "camera" else ""
    return f"""<sensor name="{name}" type="{kind}"><topic>box_check/{name}</topic>
      <update_rate>10</update_rate><always_on>true</always_on><camera>
      <horizontal_fov>{fov}</horizontal_fov>
      <image><width>{width}</width><height>{height}</height></image>
      <clip><near>{near}</near><far>{far}</far></clip>{noise}</camera></sensor>"""


def cases(names: list[str]) -> list[dict]:
    """Which box stands where: `d` from the camera to its nearest side, `turn` in degrees."""
    result = []

    def add(where, d, turn, item, **more):
        result.append(dict({"where": where, "d": d, "turn": turn, "item": item, "along": 0.0,
                            "aside": 0.0, "others": ()}, **more))  # fmt: skip

    for d in (0.5, 0.7, 0.9, 1.1, 1.4, 1.7):
        for turn in (0, 15, 30, 45):
            for item in names:
                add("table", d, turn, item)
    for n, d in enumerate((0.5, 0.8, 1.1, 1.5)):
        for turn in (0, 20, 40):
            item, left, right = (names[(n + i) % 3] for i in range(3))
            add("neighbours", d, turn, item, others=((left, 0.125, 10), (right, -0.125, -15)))
            add("end of table", d, turn, left, along=0.29, aside=0.25 if turn == 20 else 0.0)
    for n, d in enumerate((0.5, 0.8, 1.1, 1.5)):
        for turn in (0, 20, 45):
            add("floor", d, turn, names[(n + turn) % 3])
    for d in (0.6, 1.0):
        for turn in range(0, 360, 30):
            add("lying", d, turn, names[turn // 30 % 3])
    return result


class Bench:
    def __init__(self, layout: dict, quality: str, out: Path, people: bool = False):
        self.layout = layout
        self.names = [i["name"] for i in layout["items"]]
        share = Path(get_package_share_directory("rover_gazebo"))
        world = world_gen.generate(
            layout, out / "world", people=people, quality=quality, arm=True, share=share,
        )  # fmt: skip
        eye = (
            '<model name="eye"><static>true</static><pose>0 0 1.1 0 0.7 0</pose><link name="link">'
            + sensor("colour", "camera", COLOUR)
            + sensor("depth", "depth_camera", DEPTH)
            + "</link></model>"
        )
        world.write_text(world.read_text().replace("</world>", eye + "</world>"))
        self.pictures, self.depths, self.poses = [], [], {}
        self.gz = Node()
        self.gz.subscribe(Image, "box_check/colour", self.pictures.append)
        self.gz.subscribe(Image, "box_check/depth", self.depths.append)
        self.feed = PoseFeed(lambda m: self.poses.update({p.name: p for p in m.pose}))
        self.log = (out / "gazebo.log").open("w")
        self.process = subprocess.Popen(
            ["gz", "sim", "-s", "-r", "--headless-rendering", str(world)],
            stdout=self.log, stderr=subprocess.STDOUT,
        )  # fmt: skip
        self.until(lambda: self.pictures and self.depths, 240, "the simulator sent no pictures")

    def close(self) -> None:
        self.feed.close()
        self.process.terminate()
        self.process.wait(20)

    @staticmethod
    def until(condition, seconds: float, problem: str) -> None:
        end = time.monotonic() + seconds
        while not condition():
            if time.monotonic() > end:
                raise RuntimeError(problem)
            time.sleep(0.02)

    def put(self, name: str, x, y, z, yaw=0.0, pitch=0.0) -> None:
        pose = Pose(name=name.replace(" ", "_"))
        pose.position.x, pose.position.y, pose.position.z = x, y, z
        cy, sy, cp, sp = (f(a / 2) for a in (yaw, pitch) for f in (math.cos, math.sin))
        q = pose.orientation
        q.w, q.x, q.y, q.z = cy * cp, -sy * sp, cy * sp, sy * cp
        ok, reply = self.gz.request(SET_POSE, pose, Pose, Boolean, 5000)
        if not (ok and reply.data):
            raise RuntimeError(f"the simulator did not move {name}")

    def arrange(self, case: dict) -> boxes.Camera:
        """Moves boxes and camera, waits for new pictures. Returns the true camera."""
        for i, name in enumerate(self.names):
            self.put(name, AWAY + 0.3 * i, 0.0, 0.07)
        table = self.layout["stations"][0]
        x0, y0, facing = table["pose"]
        depth, _, top = table["size"]
        out = np.array((math.cos(facing), math.sin(facing)))
        left = np.array((-out[1], out[0]))
        on_table = case["where"] not in ("floor", "lying")
        ahead = depth / 2 - layout_lib.ITEM_INSET if on_table else 1.6
        middle = np.array((x0, y0)) + ahead * out + case["along"] * left
        up = layout_lib.ITEM_SIZE[2] / 2
        z = top + up if on_table else up
        if case["where"] == "lying":
            self.put(case["item"], *middle, layout_lib.ITEM_SIZE[0] / 2 + 0.002,
                     facing + math.radians(case["turn"]), math.pi / 2)  # fmt: skip
        else:
            self.put(case["item"], *middle, z + 0.002, facing + math.radians(case["turn"]))
        for name, along, turn in case["others"]:
            self.put(name, *(middle + along * left), z + 0.002, facing + math.radians(turn))
        eye = middle + (case["d"] + layout_lib.ITEM_SIZE[0] / 2) * out + case["aside"] * left
        self.put("eye", *eye, HEIGHT, facing + math.pi, PITCH)
        now = self.stamp()
        self.until(lambda: self.stamp() > now + 0.8, 120, "the simulator stands still")
        self.pictures.clear()
        self.depths.clear()
        self.until(lambda: len(self.pictures) >= PICTURES and self.depths, 120, "no new pictures")
        return camera(*eye, HEIGHT, facing + math.pi)

    def stamp(self) -> float:
        stamp = self.pictures[-1].header.stamp
        return stamp.sec + stamp.nsec * 1e-9

    def truth(self, item: str) -> tuple[float, float, float, float]:
        """x, y, underside, yaw."""
        pose = self.poses[item.replace(" ", "_")]
        p, q = pose.position, pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        return p.x, p.y, p.z - layout_lib.ITEM_SIZE[2] / 2, yaw


def camera(x: float, y: float, z: float, yaw: float) -> boxes.Camera:
    fov, width, height, *_ = COLOUR
    focal = width / 2 / math.tan(fov / 2)
    cy, sy, cp, sp = math.cos(yaw), math.sin(yaw), math.cos(PITCH), math.sin(PITCH)
    turn = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    tilt = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    optical = np.array([[0, 0, 1.0], [-1, 0, 0], [0, -1, 0]])
    matrix = np.array([[focal, 0, width / 2], [0, focal, height / 2], [0, 0, 1]])
    return boxes.Camera(matrix, turn @ tilt @ optical, np.array((x, y, z)))


def cloud(msg: Image, eye: boxes.Camera, noise: float, random) -> np.ndarray:
    """A depth picture as points in the world."""
    fov, width, height, *_ = DEPTH
    focal = width / 2 / math.tan(fov / 2)
    deep = np.frombuffer(msg.data, np.float32).reshape(height, width)
    deep = deep * (1 + noise * random.standard_normal(deep.shape))
    v, u = np.nonzero(np.isfinite(deep))
    d = deep[v, u]
    rays = np.column_stack(((u + 0.5 - width / 2) / focal, (v + 0.5 - height / 2) / focal))
    return np.column_stack((rays * d[:, None], d)) @ eye.rotation.T + eye.translation


def recognise(msg: Image, arm: dict, eye: boxes.Camera, points: np.ndarray) -> list:
    """What the arm's node makes of a picture, one list for each box."""
    low, high = arm["item_tape"]
    parcels = [
        boxes.Parcel(side, height, (height - low, height - high))
        for side, height in zip(arm["items.sides"], arm["items.heights"], strict=True)
    ]
    picture = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
    return boxes.find(picture, arm["items.hues"], parcels, eye, arm["surfaces"], points)


def places(layout: dict, step: float) -> list[tuple[float, float]]:
    """A grid over the free floor of the hall."""
    groups = ("walls", "racks", "props", "low_obstacles")
    things = [b for group in groups for b in layout_lib.boxes(layout, group)]
    things += layout_lib.stations(layout)
    xs, ys = (np.arange(-size / 2 + step / 2, size / 2, step) for size in layout["size"])
    return [(x, y) for x in xs for y in ys if min(b.distance(x, y) for b in things) > ROOM]


def look_round(bench: Bench, arm: dict, step: float, noise: float, random) -> dict:
    """The boxes stand on the table. Everything found elsewhere is a false find."""
    false, right, pictures = [], 0, 0
    spots = places(bench.layout, step)
    for x, y in spots:
        for k in range(8):
            yaw = (k + 0.5) * math.pi / 4
            bench.put("eye", x, y, HEIGHT, yaw, PITCH)
            now = bench.stamp()
            bench.until(lambda now=now: bench.stamp() > now + 0.25, 120, "it stands still")
            bench.depths.clear()
            bench.until(lambda: bench.depths, 120, "no depth picture")
            eye = camera(x, y, HEIGHT, yaw)
            points = cloud(bench.depths[-1], eye, noise, random)
            pictures += 1
            for name, found in zip(
                arm["items.names"], recognise(bench.pictures[-1], arm, eye, points), strict=True
            ):
                true = bench.truth(name)
                for box in (f.box for f in found):
                    if math.hypot(box.x - true[0], box.y - true[1]) < 0.1 * math.dist(
                        true[:2], (x, y)
                    ):
                        right += 1
                        continue
                    row = {"item": name, "from": [round(x, 2), round(y, 2), round(yaw, 2)],
                           "at": [round(v, 2) for v in (box.x, box.y, box.z)]}  # fmt: skip
                    false.append(row)
                    print(json.dumps(row), flush=True)
            del bench.pictures[:-1]
    return {"places": len(spots), "pictures": pictures, "right": right, "false": len(false),
            "rows": false}  # fmt: skip


def measure(bench: Bench, case: dict, arm: dict, noise: float, random) -> dict:
    eye = bench.arrange(case)
    points = cloud(bench.depths[-1], eye, noise, random)
    standing, lying, strangers = [], 0, 0
    there = [case["item"], *(o[0] for o in case["others"])]
    for msg in bench.pictures[:PICTURES]:
        found = recognise(msg, arm, eye, points)
        for name, candidates in zip(arm["items.names"], found, strict=True):
            if name not in there:
                strangers += len(candidates)
            elif name == case["item"] and candidates:
                best = candidates[0]
                if best.lying:
                    lying += 1
                else:
                    standing.append(best.box)
    row = {k: case[k] for k in ("where", "d", "turn", "item")}
    row |= {"strangers": strangers, "standing": len(standing), "lying": lying}
    if case["where"] == "lying":
        return row | {"right": lying >= PICTURES // 2 and not standing}
    if len(standing) < PICTURES // 2:
        return row | {"right": False}
    box = vision.combine_boxes(standing)
    x, y, z, yaw = bench.truth(case["item"])
    off = math.hypot(box.x - x, box.y - y)
    turn = abs(math.degrees(math.remainder(box.yaw - yaw, math.pi / 2)))
    return row | {
        "off_mm": round(1000 * off, 1), "height_mm": round(1000 * (box.z - z), 1),
        "turn_deg": round(turn, 2), "right": off < NEAR and turn < TURNED,
    }  # fmt: skip


def summary(rows: list[dict]) -> dict:
    result = {}
    for where in dict.fromkeys(r["where"] for r in rows):
        some = [r for r in rows if r["where"] == where]
        measured = [r for r in some if "off_mm" in r]
        result[where] = {"right": sum(r["right"] for r in some), "of": len(some)}
        for key in ("off_mm", "height_mm", "turn_deg"):
            if measured:
                result[where][f"largest_{key}"] = max(abs(r[key]) for r in measured)
    return result


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--out", type=Path, default=Path("out/box_check"))
    parser.add_argument("--quality", choices=("low", "high"), default="high")
    parser.add_argument("--depth-noise", type=float, default=0.0,
                        help="share of the distance; the simulated camera has none")  # fmt: skip
    parser.add_argument("--hall", type=float, metavar="STEP",
                        help="look round from places this many metres apart")  # fmt: skip
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    share = Path(get_package_share_directory("rover_gazebo"))
    layout = layout_lib.load(layout_lib.find("warehouse", share))
    config = Path(get_package_share_directory("rover_arm")) / "config/arm.yaml"
    arm = yaml.safe_load(config.read_text())["arm"]["ros__parameters"]
    random = np.random.default_rng(1)
    bench = Bench(layout, args.quality, args.out, people=args.hall is not None)
    rows = []
    try:
        if args.hall:
            report = look_round(bench, arm, args.hall, args.depth_noise, random)
            report = {"quality": args.quality, "depth_noise": args.depth_noise} | report
            (args.out / "report.json").write_text(json.dumps(report, indent=1))
            print(json.dumps({k: v for k, v in report.items() if k != "rows"}))
            sys.exit(1 if report["false"] else 0)
        for case in cases(bench.names):
            rows.append(measure(bench, case, arm, args.depth_noise, random))
            print(json.dumps(rows[-1]), flush=True)
    finally:
        bench.close()
    report = {"quality": args.quality, "depth_noise": args.depth_noise, "summary": summary(rows),
              "strangers": sum(r["strangers"] for r in rows), "rows": rows}  # fmt: skip
    (args.out / "report.json").write_text(json.dumps(report, indent=1))
    print(json.dumps({k: v for k, v in report.items() if k != "rows"}, indent=1))
    sys.exit(0 if all(r["right"] for r in rows if r["where"] != "lying") else 1)


if __name__ == "__main__":
    main()
