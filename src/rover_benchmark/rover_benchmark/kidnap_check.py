"""Move the robot without telling it, and judge by ground truth what it then believes.

    ros2 run rover_benchmark kidnap_check --out out/kidnap_check

Starts the simulation, has the robot explore the hall, and then lifts it to one spot after another,
some of them in aisles that look alike. A spot counts as
  found       it noticed, and the place it then believes to be at is right (within 0.4 m, 15 deg)
  asked       it noticed and asked to be shown; with the true spot shown it then found it
  WRONG       it believes to be somewhere else than it is, or did not notice
Exits 0 only if no spot is WRONG.
"""

import argparse
import json
import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from gz.transport13 import Node as GzNode
from nav_msgs.msg import OccupancyGrid
from PIL import Image
from sensor_msgs.msg import CompressedImage, LaserScan
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener

from rover_benchmark import geometry
from rover_benchmark.sim import Simulation, Watcher, leave, load_layout, search_timeout
from rover_gazebo.kidnap import kidnap
from rover_interfaces.msg import MissionStatus, PlaceArray, VoiceCommand

# World coordinates (x, y, yaw). The aisles between the racks (x = -2.5, 0.5, 3.5) look alike.
SPOTS = [
    (0.5, 1.0, 1.57),  # middle aisle
    (8.0, 2.5, 3.14),
    (-2.5, -1.0, -1.57),  # an aisle like it
    (-8.0, -0.5, 0.5),
    (3.5, 2.0, 1.57),  # and another
    (2.0, -5.0, 0.0),
    (-7.5, 5.0, -0.7),  # by the office
    (9.0, -3.0, 2.0),
]
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class KidnapCheck(Watcher):
    def __init__(self, layout: dict):
        super().__init__("kidnap_check", layout)
        self.lost = False
        self.said = []
        self.status = None
        self.map = None
        self.scan = None
        self.frames = None  # of the clip, while one is recorded
        self.places = {}
        self.create_subscription(OccupancyGrid, "map", lambda m: setattr(self, "map", m), LATCHED)
        self.create_subscription(PlaceArray, "places", self.on_places, LATCHED)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.gz = GzNode()
        self.command = self.create_publisher(VoiceCommand, "voice/command", 10)
        self.shown = self.create_publisher(PoseWithCovarianceStamped, "initialpose", 1)
        self.create_timer(1.0, self.trace)
        self.create_subscription(Bool, "localisation/lost", self.on_lost, LATCHED)
        self.create_subscription(String, "voice/say", self.on_say, 50)
        self.create_subscription(
            MissionStatus, "mission/status", lambda m: setattr(self, "status", m), LATCHED
        )

    def trace(self):
        if self.truth:
            distance, turn = self.error()
            print(f"[{self.stamp():7.1f}] truth error {distance:.2f} m {turn:.0f} deg", flush=True)

    def record(self, frames: Path):
        """From now on keeps the chase camera and the robot's belief, a picture every 0.2 s."""
        self.frames = []
        self.create_subscription(
            LaserScan, "scan", lambda m: setattr(self, "scan", m), qos_profile_sensor_data
        )

        def on_image(msg: CompressedImage):
            if self.frames is None or (self.frames and self.now() - self.frames[-1][0] < 0.2):
                return
            scene = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
            self.frames.append((self.now(), side_by_side(self, scene)))

        self.create_subscription(
            CompressedImage, "film/chase_view/compressed", on_image, qos_profile_sensor_data
        )

    def on_places(self, msg: PlaceArray):
        self.places = {p.name: (p.pose.position.x, p.pose.position.y) for p in msg.places}

    def on_lost(self, msg: Bool):
        self.lost = msg.data

    def on_say(self, msg: String):
        self.said.append(msg.data)
        print(f"[{self.stamp():7.1f}] robot: {msg.data}", flush=True)

    def wait_for(self, condition, sim_timeout: float) -> bool:
        start, deadline = self.now(), time.monotonic() + max(sim_timeout * 4, 20.0)
        while not condition():
            if self.now() - start > sim_timeout or time.monotonic() > deadline:
                return False
            rclpy.spin_once(self, timeout_sec=0.05)
        return True

    def order(self, action: int, place: str = ""):
        self.command.publish(VoiceCommand(action=action, place=place, confidence=1.0))

    def error(self) -> tuple[float, float]:
        """How far the robot's belief is from the truth, m and degrees."""
        try:
            t = self.buffer.lookup_transform("map", "base_footprint", Time()).transform
        except TransformException:
            return math.inf, math.inf
        yaw = 2.0 * math.atan2(t.rotation.z, t.rotation.w)
        x, y, heading = geometry.to_map(self.layout["start"], *self.truth)
        return (
            math.hypot(t.translation.x - x, t.translation.y - y),
            math.degrees(abs(math.remainder(yaw - heading, math.tau))),
        )

    def right(self) -> bool:
        distance, turn = self.error()
        return distance < 0.4 and turn < 15.0

    def show(self):
        """The true spot, rounded as a person pointing at a map would."""
        x, y, yaw = geometry.to_map(self.layout["start"], *self.truth)
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.pose.pose.position.x, msg.pose.pose.position.y = round(x * 2) / 2, round(y * 2) / 2
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)
        self.shown.publish(msg)

    def spot(self, where) -> dict:
        self.wait_for(lambda: False, 12.0)  # a saved state of SLAM that is old enough
        self.wait_for(self.still, 10.0)
        before = self.error()
        said = len(self.said)
        if not kidnap(self.gz, *where):
            raise RuntimeError("the simulator did not move the robot")
        moved = self.now()
        noticed = self.wait_for(lambda: self.lost, 20.0)
        result = {"spot": where, "error_before": round(before[0], 2), "noticed": noticed}
        if noticed:
            result["noticed_after"] = round(self.now() - moved, 1)
            self.wait_for(
                lambda: not self.lost or any("show me" in s for s in self.said[said:]), 90.0
            )
            asked = self.lost
            if asked:
                self.wait_for(lambda: False, 2.0)
                self.show()
                self.wait_for(lambda: not self.lost, 90.0)
        else:
            asked = False
        self.wait_for(lambda: False, 4.0)
        distance, turn = self.error()
        result.update(
            asked=asked,
            found_again=noticed and not self.lost,
            error=round(distance, 2),
            heading_error_deg=round(turn),
            seconds=round(self.now() - moved, 1),
        )
        if not noticed:
            verdict = "found" if self.right() else "WRONG"  # SLAM may have caught a small move
        elif self.lost:
            verdict = "lost"  # said so: not a wrong answer, but no help either
        else:
            verdict = ("asked" if asked else "found") if self.right() else "WRONG"
        result["verdict"] = verdict
        print(json.dumps(result), flush=True)
        return result


COLOURS = {
    "found": (60, 160, 30),
    "asked": (0, 150, 230),
    "lost": (130, 130, 130),
    "WRONG": (30, 30, 220),
}


def map_picture(grid: OccupancyGrid, scale: int):
    """The robot's map and the function from map coordinates to its pixels."""
    info = grid.info
    cells = np.array(grid.data, np.int8).reshape(info.height, info.width)
    image = np.full((info.height, info.width), 190, np.uint8)
    image[(cells >= 0) & (cells < 50)] = 250
    image[cells >= 50] = 40
    image = cv2.cvtColor(
        cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST),
        cv2.COLOR_GRAY2BGR,
    )[::-1].copy()

    def pixel(x: float, y: float) -> tuple[int, int]:
        column = (x - info.origin.position.x) / info.resolution * scale
        row = (y - info.origin.position.y) / info.resolution * scale
        return round(column), round(image.shape[0] - row)

    return image, pixel


def side_by_side(node: "KidnapCheck", scene: np.ndarray) -> np.ndarray:
    """One frame of the clip: the scene, and what the robot believes on its map."""
    image, pixel = map_picture(node.map, 2)
    try:
        t = node.buffer.lookup_transform("map", "base_footprint", Time()).transform
        x, y = t.translation.x, t.translation.y
        yaw = 2.0 * math.atan2(t.rotation.z, t.rotation.w)
        scan = node.scan
        for i, r in enumerate(scan.ranges):
            if scan.range_min < r < scan.range_max:
                a = yaw + scan.angle_min + i * scan.angle_increment
                at = pixel(x + r * math.cos(a), y + r * math.sin(a))
                cv2.circle(image, at, 2, (40, 40, 230), -1)
        colour = (30, 30, 220) if node.lost else (60, 160, 30)
        cv2.circle(image, pixel(x, y), 11, colour, -1, cv2.LINE_AA)
        cv2.arrowedLine(image, pixel(x, y), pixel(x + math.cos(yaw), y + math.sin(yaw)), colour,
                        4, cv2.LINE_AA, tipLength=0.4)  # fmt: skip
    except (TransformException, AttributeError):
        pass
    height = 540
    image = cv2.resize(image, (round(image.shape[1] * height / image.shape[0]), height))
    frame = np.hstack([cv2.resize(scene, (960, height)), image])
    bar = np.zeros((60, frame.shape[1], 3), np.uint8)
    said = node.said[-1] if node.said else ""
    cv2.putText(bar, said, (16, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.85, (255, 255, 255), 2,
                cv2.LINE_AA)  # fmt: skip
    cv2.putText(frame, "simulator", (16, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
    cv2.putText(frame, "the robot's map and lidar", (976, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                (40, 40, 40), 2)  # fmt: skip
    return np.vstack([frame, bar])


def write_clip(path: Path, frames: list) -> None:
    pictures = [
        Image.fromarray(cv2.cvtColor(cv2.resize(f, None, fx=0.6, fy=0.6), cv2.COLOR_BGR2RGB))
        for _, f in frames
    ]
    times = [at for at, _ in frames]
    durations = [round(1000 * (b - a)) for a, b in zip(times, times[1:], strict=False)] + [1500]
    pictures[0].save(
        path, save_all=True, append_images=pictures[1:], duration=durations, loop=0, quality=70
    )


def draw(path: Path, grid: OccupancyGrid, layout: dict, results: list) -> None:
    """The robot's own map with the true spots it was put at, numbered, in the verdict's colour."""
    image, pixel = map_picture(grid, 3)

    for number, result in enumerate(results, 1):
        x, y, yaw = geometry.to_map(layout["start"], *result["spot"])
        colour = COLOURS[result["verdict"]]
        at = pixel(x, y)
        cv2.arrowedLine(image, at, pixel(x + math.cos(yaw), y + math.sin(yaw)), colour, 4,
                        cv2.LINE_AA, tipLength=0.4)  # fmt: skip
        cv2.circle(image, at, 17, colour, -1, cv2.LINE_AA)
        cv2.putText(image, str(number), (at[0] - 7, at[1] + 7), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                    (255, 255, 255), 2, cv2.LINE_AA)  # fmt: skip
    for i, (verdict, colour) in enumerate(COLOURS.items()):
        count = sum(r["verdict"] == verdict for r in results)
        label = f"{'shown, then found' if verdict == 'asked' else verdict}: {count}"
        cv2.putText(image, label, (20, 40 + 32 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.8, colour, 2,
                    cv2.LINE_AA)  # fmt: skip
    cv2.imwrite(str(path), image)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", type=Path, default=Path("out/kidnap_check"))
    parser.add_argument("--spots", type=int, default=len(SPOTS))
    parser.add_argument("--clip", type=int, default=0, help="record the move to this spot, 1..")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    layout = load_layout()
    extra = ["chase_view:=true"] if args.clip else []
    sim = Simulation(args.out / "launch.log", "kidnap_watch:=true", *extra)
    node = None
    results = []
    try:
        rclpy.init()
        node = KidnapCheck(layout)
        if not node.wait_for(lambda: node.status is not None and node.truth is not None, 120.0):
            raise RuntimeError("the robot did not come up")
        node.wait_for(lambda: False, 10.0)
        node.order(VoiceCommand.EXPLORE)
        node.wait_for(lambda: node.status.state == MissionStatus.EXPLORING, 30.0)
        node.wait_for(lambda: node.status.state != MissionStatus.EXPLORING, search_timeout(layout))
        print(f"explored, state {node.status.state}, lost {node.lost}", flush=True)
        false_alarms = sum("moved" in s for s in node.said)
        places = dict(node.places)
        for number, where in enumerate(SPOTS[: args.spots], 1):
            if number == args.clip:
                node.record(args.out)
                node.wait_for(lambda: False, 3.0)
            results.append(node.spot(where))
            if number == args.clip and node.frames:
                write_clip(args.out / "kidnapped.webp", node.frames)
                node.frames = None
        report = {
            "false_alarms_while_exploring": false_alarms,
            "spots": results,
            "count": {
                v: sum(r["verdict"] == v for r in results)
                for v in ("found", "asked", "lost", "WRONG")
            },
            # How far each place known before the first move has wandered, m.
            "places_moved": {
                name: round(math.dist(at, node.places.get(name, (math.inf, math.inf))), 2)
                for name, at in places.items()
            },
            "contacts": node.collisions,
            "crashed": sim.crashed(),
        }
        (args.out / "report.json").write_text(json.dumps(report, indent=1))
        draw(args.out / "spots.png", node.map, layout, results)
        print(json.dumps(report["count"]), "false alarms:", false_alarms, flush=True)
    finally:
        leave(node)
        sim.stop()
    sys.exit(1 if report["count"]["WRONG"] or false_alarms else 0)


if __name__ == "__main__":
    main()
