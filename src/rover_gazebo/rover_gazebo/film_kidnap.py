"""A short clip of the robot being moved: the scene beside what the robot believes.

With the demo running with the chase view and the kidnap watch, and the hall explored:

    ros2 launch rover_bringup rover.launch.py chase_view:=true kidnap_watch:=true
    ros2 run rover_gazebo film_kidnap X Y YAW --out out/kidnapped.webp

X Y YAW are world coordinates. It films for a moment, moves the robot and films until the robot
has found itself again. Film equipment, not part of the robot.
"""

import argparse
import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from gz.transport13 import Node as GzNode
from nav_msgs.msg import OccupancyGrid
from PIL import Image
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage, LaserScan
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener

from rover_gazebo.kidnap import kidnap

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
HEIGHT = 540
PANEL = 810  # width of the map beside the scene
EVERY = 0.25  # s of simulated time between pictures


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


class Film(Node):
    def __init__(self):
        super().__init__("film_kidnap", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.map = None
        self.scan = None
        self.lost = False
        self.was_lost = False
        self.said = ""
        self.frames: list = []
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(OccupancyGrid, "map", lambda m: setattr(self, "map", m), LATCHED)
        self.create_subscription(
            LaserScan, "scan", lambda m: setattr(self, "scan", m), qos_profile_sensor_data
        )
        self.create_subscription(Bool, "localisation/lost", self.on_lost, LATCHED)
        self.create_subscription(String, "voice/say", self.on_say, 10)
        self.create_subscription(
            CompressedImage, "film/chase_view/compressed", self.on_image, qos_profile_sensor_data
        )

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_lost(self, msg: Bool):
        self.lost = msg.data
        self.was_lost = self.was_lost or msg.data

    def on_say(self, msg: String):
        # Only what belongs to this story.
        if self.was_lost or "moved" in msg.data:
            if any(word in msg.data for word in ("moved", "found myself", "show me")):
                self.said = msg.data

    def on_image(self, msg: CompressedImage):
        if self.map is None or (self.frames and self.now() - self.frames[-1][0] < EVERY):
            return
        scene = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        self.frames.append((self.now(), self.frame(scene)))

    def belief(self) -> np.ndarray:
        image, pixel = map_picture(self.map, 2)
        try:
            t = self.buffer.lookup_transform("map", "base_footprint", Time()).transform
        except TransformException:
            return image
        x, y = t.translation.x, t.translation.y
        yaw = 2.0 * math.atan2(t.rotation.z, t.rotation.w)
        scan = self.scan
        for i, r in enumerate(scan.ranges if scan else []):
            if scan.range_min < r < scan.range_max:
                a = yaw + scan.angle_min + i * scan.angle_increment
                at = pixel(x + r * math.cos(a), y + r * math.sin(a))
                cv2.circle(image, at, 2, (40, 40, 230), -1)
        colour = (30, 30, 220) if self.lost else (60, 160, 30)
        cv2.circle(image, pixel(x, y), 11, colour, -1, cv2.LINE_AA)
        ahead = pixel(x + math.cos(yaw), y + math.sin(yaw))
        cv2.arrowedLine(image, pixel(x, y), ahead, colour, 4, cv2.LINE_AA, tipLength=0.4)
        return image

    def frame(self, scene: np.ndarray) -> np.ndarray:
        image = self.belief()
        # A fixed panel: the map grows while SLAM sees more, the clip's pictures must not.
        scale = min(PANEL / image.shape[1], HEIGHT / image.shape[0])
        small = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        image = np.full((HEIGHT, PANEL, 3), 190, np.uint8)
        top, left = (HEIGHT - small.shape[0]) // 2, (PANEL - small.shape[1]) // 2
        image[top : top + small.shape[0], left : left + small.shape[1]] = small
        frame = np.hstack([cv2.resize(scene, (960, HEIGHT)), image])
        title = np.full((44, frame.shape[1], 3), 255, np.uint8)
        cv2.putText(title, "simulator", (16, 30), 0, 0.8, (40, 40, 40), 2, cv2.LINE_AA)
        cv2.putText(title, "the robot's map and lidar", (976, 30), 0, 0.8, (40, 40, 40), 2,
                    cv2.LINE_AA)  # fmt: skip
        bar = np.zeros((60, frame.shape[1], 3), np.uint8)
        cv2.putText(bar, self.said, (16, 40), 0, 0.85, (255, 255, 255), 2, cv2.LINE_AA)
        return np.vstack([title, frame, bar])

    def spin_for(self, seconds: float, until=lambda: False):
        deadline = time.monotonic() + seconds * 6 + 30.0
        while self.now() == 0.0 and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)  # the simulator's clock has not arrived yet
        start = self.now()
        while self.now() - start < seconds and not until() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)


def write_clip(path: Path, frames: list, speed: float = 1.0) -> None:
    pictures = [
        Image.fromarray(cv2.cvtColor(cv2.resize(f, None, fx=0.6, fy=0.6), cv2.COLOR_BGR2RGB))
        for _, f in frames
    ]
    times = [at for at, _ in frames]
    steps = [b - a for a, b in zip(times, times[1:], strict=False)]
    durations = [max(20, round(1000 * s / speed)) for s in steps] + [2000]
    pictures[0].save(
        path, save_all=True, append_images=pictures[1:], duration=durations, loop=0, quality=70
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("x", type=float)
    parser.add_argument("y", type=float)
    parser.add_argument("yaw", type=float)
    parser.add_argument("--out", type=Path, default=Path("out/kidnapped.webp"))
    args = parser.parse_args()
    rclpy.init()
    film = Film()
    try:
        film.spin_for(60.0, lambda: bool(film.frames))
        if not film.frames:
            sys.exit("no pictures: is the chase view on, and is there a map?")
        film.spin_for(3.0)
        if not kidnap(GzNode(), args.x, args.y, args.yaw):
            sys.exit("the simulator did not move the robot")
        film.spin_for(30.0, lambda: film.was_lost)
        film.spin_for(60.0, lambda: film.was_lost and not film.lost)
        film.spin_for(3.0)
        args.out.parent.mkdir(parents=True, exist_ok=True)
        write_clip(args.out, film.frames)
        seconds = film.frames[-1][0] - film.frames[0][0]
        print(f"{args.out}: {len(film.frames)} pictures, {seconds:.0f} simulated s")
    finally:
        film.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
