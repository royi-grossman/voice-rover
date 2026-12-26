"""Send the robot to sweep an area and measure by ground truth how much of the floor it covered.

    ros2 run rover_benchmark sweep_check --out out/sweep_check

The robot goes to the area first (exploring until it has seen the sign), then is told to sweep it.
The floor of the area is cut into 5 cm cells; a cell the true building leaves free counts as swept
when the robot's true middle passed within half the robot's width of it. Also measured: the share
of what the robot could reach at all, keeping its lane clearance from everything. Exits 0 only if
it covers 80 percent of what it could reach and touches nothing.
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
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from rover_benchmark import geometry
from rover_benchmark.sim import Simulation, Watcher, leave, load_layout, search_timeout
from rover_gazebo import layout as layout_lib
from rover_interfaces.msg import MissionStatus, PlaceArray, VoiceCommand
from rover_sweep import core

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
CELL = 0.05  # m
SWEEP_TIMEOUT = 600.0


def true_grid(layout: dict) -> core.Grid:
    """The building in world coordinates: occupied wherever a box stands, low ones too."""
    wide, deep = layout["size"]
    origin = (-wide / 2, -deep / 2)
    shape = (round(deep / CELL), round(wide / CELL))
    x = origin[0] + (np.arange(shape[1]) + 0.5) * CELL
    y = origin[1] + (np.arange(shape[0]) + 0.5) * CELL
    x, y = np.meshgrid(x, y)
    cells = np.zeros(shape, np.int8)
    for box in layout_lib.all_boxes(layout):
        c, s = math.cos(box.yaw), math.sin(box.yaw)
        dx, dy = x - box.x, y - box.y
        inside = (np.abs(c * dx + s * dy) <= box.size_x / 2) & (
            np.abs(c * dy - s * dx) <= box.size_y / 2
        )
        cells[inside] = 100
    cells[0, :] = cells[-1, :] = cells[:, 0] = cells[:, -1] = 100
    return core.Grid(cells, CELL, origin)


def judge(layout: dict, area: core.Area, track: list) -> dict:
    grid = true_grid(layout)
    floor = core.floor(grid, area)
    reachable = floor & core.swept_from(grid, core.room(grid))
    done = core.swept(grid, [(x, y) for x, y, _ in track])
    return {
        "floor_m2": round(float(floor.sum()) * CELL**2, 1),
        "reachable_m2": round(float(reachable.sum()) * CELL**2, 1),
        "share_of_floor": round(float((floor & done).sum() / floor.sum()), 3),
        "share_of_reachable": round(float((reachable & done).sum() / reachable.sum()), 3),
    }


def draw(path: Path, layout: dict, area: core.Area, track: list, result: dict) -> None:
    """The area from above: true obstacles, what was swept, and the way the robot went."""
    grid = true_grid(layout)
    floor = core.floor(grid, area)
    done = core.swept(grid, [(x, y) for x, y, _ in track])
    image = np.full((*grid.cells.shape, 3), 250, np.uint8)
    image[grid.cells >= 50] = (60, 60, 60)
    image[floor] = (215, 215, 245)
    image[floor & done] = (150, 215, 140)
    scale = 6
    image = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
    pixels = (np.array([p[:2] for p in track]) - grid.origin) / CELL * scale
    cv2.polylines(image, [pixels.astype(np.int32)], False, (150, 70, 30), 3, cv2.LINE_AA)
    corner = (np.array(area.centre) - grid.origin) / CELL * scale
    half = 5.5 / CELL * scale / 2
    left, right = int(max(0, corner[0] - half)), int(min(image.shape[1], corner[0] + half))
    low, high = int(max(0, corner[1] - half)), int(min(image.shape[0], corner[1] + half))
    image = image[low:high, left:right][::-1].copy()
    bar = np.full((70, image.shape[1], 3), 255, np.uint8)
    text = f"swept {result['share_of_floor']:.0%} of the floor (green), by ground truth"
    cv2.putText(bar, text, (14, 44), 0, 0.75, (30, 30, 30), 2, cv2.LINE_AA)
    cv2.imwrite(str(path), np.vstack([image, bar]))


class SweepCheck(Watcher):
    def __init__(self, layout: dict):
        super().__init__("sweep_check", layout)
        self.status = None
        self.said = []
        self.places = {}
        self.way = None  # true poses while the sweep runs
        self.command = self.create_publisher(VoiceCommand, "voice/command", 10)
        self.create_subscription(String, "voice/say", self.on_say, 50)
        self.create_subscription(PlaceArray, "places", self.on_places, LATCHED)
        self.create_subscription(
            MissionStatus, "mission/status", lambda m: setattr(self, "status", m), LATCHED
        )

    def on_truth(self, msg):
        super().on_truth(msg)
        if self.way is not None and (
            not self.way or math.dist(self.way[-1][:2], self.truth[:2]) > 0.03
        ):
            self.way.append(self.truth)

    def on_places(self, msg: PlaceArray):
        self.places = {p.name: p.pose for p in msg.places}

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


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", type=Path, default=Path("out/sweep_check"))
    parser.add_argument("--place", default="area B")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    layout = load_layout()
    sim = Simulation(args.out / "launch.log")
    node = None
    try:
        rclpy.init()
        node = SweepCheck(layout)
        if not node.wait_for(lambda: node.status is not None and node.truth is not None, 120.0):
            raise RuntimeError("the robot did not come up")
        node.wait_for(lambda: False, 10.0)
        node.order(VoiceCommand.GO_TO, args.place)
        if not node.wait_for(
            lambda: node.status.state == MissionStatus.SUCCEEDED, search_timeout(layout)
        ):
            raise RuntimeError(f"the robot did not get to {args.place}")
        node.wait_for(lambda: False, 3.0)
        pose = node.places[args.place]
        yaw = 2.0 * math.atan2(pose.orientation.z, pose.orientation.w)
        start = layout["start"]
        x, y = geometry.to_world(start, pose.position.x, pose.position.y)
        # The same rule as the robot's, with the building's own walls: they run along the world's axes.
        area = core.area_of(x, y, core.squared(yaw + start["yaw"], 0.0))
        node.way = []
        began, said = node.now(), len(node.said)
        node.order(VoiceCommand.SWEEP, args.place)
        finished = node.wait_for(
            lambda: any("I have swept" in s for s in node.said[said:]), SWEEP_TIMEOUT
        )
        result = {
            "place": args.place,
            "finished": finished,
            "seconds": round(node.now() - began, 1),
            **judge(layout, area, node.way),
            "robot_said": node.said[said:],
            "contacts": node.collisions,
            "crashed": sim.crashed(),
        }
        (args.out / "report.json").write_text(json.dumps(result, indent=1))
        draw(args.out / "swept.png", layout, area, node.way, result)
        print(json.dumps(result), flush=True)
    finally:
        leave(node)
        sim.stop()
    passed = result["finished"] and result["share_of_reachable"] >= 0.8 and not result["contacts"]
    sys.exit(0 if passed else 1)


if __name__ == "__main__":
    main()
