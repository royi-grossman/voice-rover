"""Somebody puts a box anywhere on the table, from the console: does the robot find it?

    ros2 run rover_benchmark place_check --seed 1 --rounds 3 --out out/place_check

Each round puts one box at a random place and angle the way the console does, then asks the robot
to bring it to area B; before the next round delivered boxes are put back on the table. Judged by
the simulator's truth: the box stands where it was put, the robot brings it, and the only programs
that hear where it is are the console's bridge and this one.
"""

import argparse
import json
import math
import random
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.qos import DurabilityPolicy, QoSProfile

from rover_arm import kinematics
from rover_benchmark import judge
from rover_benchmark.arm_check import ArmCheck
from rover_benchmark.scenario import StepFailed
from rover_benchmark.sim import Simulation, leave
from rover_gazebo import layout as layout_lib
from rover_gazebo.box_placer import Table
from rover_interfaces.msg import BoxSpot, BoxSpots

PLACE = "area b"
MAX_TURN = 0.7  # rad: up to nearly half a quarter turn, after which the next side faces the robot
TILTED = 0.97  # cosine of the angle to upright: 14 degrees
OPEN = 0.06  # m, both fingers together
LETTING_GO = 0.0415  # m, both fingers together: 1.5 mm wider than around a box
CLOSE = 0.01  # m between the wish and where the box is
MAY_LISTEN = {"box_placer", "rosbridge_websocket"}  # and this program


def stands_there(table: Table, box: tuple[float, float, float, float], wish) -> bool:
    """Whether the box really stands at the wished place. `box` is x, y, height and uprightness from
    the simulator: the box placer's own message only repeats what it was asked to do."""
    x, y, height, up = box
    along, inset = table.spot(x, y)
    off = max(abs(along - wish.along), abs(inset - wish.inset))
    return table.holds(x, y, height) and up > 0.99 and off <= CLOSE


class PlaceCheck(ArmCheck):
    # Set here because poses arrive while the base class is still being set up.
    watched = ""  # the box of this round
    tilted = None  # when it first leaned over, and what the robot was doing
    opened = None  # how it stood when the fingers let go of it
    gripped = None  # how far off the middle the pads took hold of it, m
    wide = False  # the fingers have been open

    def __init__(self, layout: dict, seed: int):
        super().__init__(layout)
        self.random = random.Random(seed)
        self.spots = None
        self.table = Table(*layout_lib.stations(layout))
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(BoxSpots, "sim/boxes", self.on_spots, latched)
        self.wish = self.create_publisher(BoxSpot, "sim/place_box", 10)

    def on_spots(self, msg: BoxSpots) -> None:
        self.spots = msg

    def on_dynamic_poses(self, msg) -> None:
        super().on_dynamic_poses(msg)
        if self.tilted is None and self.watched in self.items:
            *_, height, up = self.items[self.watched]
            if up < TILTED:
                self.tilted = {"at_s": self.stamp(), "height_m": round(height, 3),
                               "robot": self.status.detail if self.status else ""}  # fmt: skip

    def on_joints(self, msg) -> None:
        super().on_joints(msg)
        fingers = [p for n, p in zip(msg.name, msg.position, strict=True) if "gripper" in n]
        self.note_grip(msg, fingers)
        placing = self.status and self.status.detail.startswith("putting")
        if len(fingers) != 2 or not placing or self.watched not in self.items:
            return
        if self.opened is None and sum(fingers) > LETTING_GO:
            *_, height, up = self.items[self.watched]
            self.opened = {"at_s": self.stamp(), "height_m": round(height, 4),
                           "tilt_deg": round(math.degrees(math.acos(max(-1.0, min(1.0, up)))), 1),
                           "fingers_m": [round(p, 4) for p in fingers]}  # fmt: skip

    def note_grip(self, msg, fingers: list[float]) -> None:
        """Where the middle of the box is, seen from the point between the pads, when they close."""
        if len(fingers) != 2 or self.gripped or self.watched not in self.items or not self.truth:
            return
        self.wide = self.wide or sum(fingers) > OPEN
        if not self.wide or sum(fingers) > LETTING_GO:
            return
        place = self.in_grip(msg)
        self.gripped = place and {"off_along_the_pads_m": round(place[0], 4),
                                  "off_between_the_pads_m": round(place[1], 4),
                                  "below_the_pads_m": round(place[2], 4)}  # fmt: skip

    def in_grip(self, msg) -> tuple[float, float, float] | None:
        """The middle of the box, seen from the point between the pads: along, between, below."""
        angles = dict(zip(msg.name, msg.position, strict=True))
        if not self.truth or any(name not in angles for name in kinematics.JOINTS):
            return None
        joints = [angles[name] for name in kinematics.JOINTS]
        x, y, z = kinematics.position(joints)
        rx, ry, yaw = self.truth
        c, s = math.cos(yaw), math.sin(yaw)
        bx, by, height, _ = self.items[self.watched or "red box"]
        dx, dy = bx - (rx + c * x - s * y), by - (ry + s * x + c * y)
        across = yaw + joints[0] - joints[5]  # the fingers close at a right angle to this
        c, s = math.cos(across), math.sin(across)
        return c * dx + s * dy, -s * dx + c * dy, z - height - layout_lib.ITEM_SIZE[2] / 2

    def ask(self, item: str, along: float, inset: float, turn: float) -> None:
        """Has the box put there and waits for the answer."""
        self.spots = None
        self.wish.publish(BoxSpot(item=item, along=along, inset=inset, turn=turn))
        if not self.spin_until(lambda: self.spots is not None, 10):
            raise StepFailed("the box placer does not answer")

    def spot(self, item: str) -> BoxSpot:
        return next(b for b in self.spots.boxes if b.item == item)

    def listeners(self) -> set[str]:
        """Every other program that receives where a box is or was put."""
        topics = ("sim/boxes", "sim/place_box")
        nodes = {i.node_name for t in topics for i in self.get_subscriptions_info_by_topic(t)}
        return nodes - {self.get_name()}

    def put(self, item: str) -> BoxSpot:
        """At a random free place."""
        limits = self.spots
        for attempt in range(1, 61):
            if attempt % 20 == 0:  # the others leave no room: move one of them
                other = self.random.choice([b for b in self.spots.boxes if b.item != item])
                if other.on_table:
                    side = -1.0 if other.along < 0 else 1.0
                    self.wish.publish(BoxSpot(item=other.item, along=side * limits.along_max,
                                              inset=limits.inset_min))  # fmt: skip
                    self.wait(1.0)
            wish = BoxSpot(
                item=item,
                along=self.random.uniform(-limits.along_max, limits.along_max),
                inset=self.random.uniform(limits.inset_min, limits.inset_max),
                turn=self.random.uniform(-MAX_TURN, MAX_TURN),
            )
            self.ask(item, wish.along, wish.inset, wish.turn)
            if not self.spots.refused:
                self.wait(1.0)
                return wish
        raise StepFailed(f"no free place: {self.spots.refused}")

    def round(self, item: str, place: str) -> dict:
        wish = self.put(item)
        placed = {"along": round(wish.along, 3), "inset": round(wish.inset, 3),
                  "turn": round(wish.turn, 2)}  # fmt: skip
        print(f"the {item} is put at {placed}", flush=True)
        if not stands_there(self.table, self.items[item], wish):
            return {"ok": False, "why": "the box is not where it was put", "placed": placed}
        self.watched, self.tilted, self.opened = item, None, None
        self.gripped, self.wide = None, False
        try:
            result = self.deliver(item, place)
        except StepFailed as failure:
            result = {"ok": False, "why": str(failure)}
            self.send_text("stop")
            self.wait(3.0)
        return {**result, "placed": placed, "first_tilted": self.tilted,
                "when_let_go": self.opened, "gripped": self.gripped}  # fmt: skip

    def rounds(self, number: int) -> list[dict]:
        results = []
        for item in (sorted(self.names.values()) * number)[:number]:
            print(f"=== bring the {item} to {PLACE}", flush=True)
            self.largest_tilts()
            try:
                for other in self.names.values():
                    if other != item and not self.spot(other).on_table:
                        self.put(other)  # back from where the robot has brought it
                result = self.round(item, PLACE)
            except StepFailed as failure:  # such as a box still in the robot's hand
                result = {"ok": False, "why": str(failure)}
            tilts = result["largest_tilt_deg"] = self.largest_tilts()
            result["ok"] = result["ok"] and max(tilts.values(), default=0.0) <= judge.MAX_TILT
            results.append({"item": item, **result})
            print(json.dumps(results[-1]), flush=True)
        return results


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("out/place_check"))
    parser.add_argument("--rounds", type=int, default=3)
    parser.add_argument("--no-people", action="store_true")
    parser.add_argument("--seed", type=int, default=1, help="places, odometry and IMU noise")
    parser.add_argument("--layout", type=Path, help="another layout file")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    share = Path(get_package_share_directory("rover_gazebo"))
    layout_file = (args.layout or share / "config/warehouse.yaml").resolve()
    layout = layout_lib.load(layout_file)

    simulation = Simulation(
        args.out / "launch.log",
        "arm:=true",
        f"seed:={args.seed}",
        f"layout:={layout_file}",
        f"people:={'false' if args.no_people else 'true'}",
    )
    rclpy.init()
    node = None
    try:
        node = PlaceCheck(layout, args.seed)
        ready = node.spin_until(
            lambda: node.truth and node.map and node.items and node.arm_joints and node.spots, 150
        )
        if not ready or not node.spin_until(lambda: node.text_in.get_subscription_count() > 0, 60):
            raise RuntimeError("the robot did not come up, see launch.log")
        node.wait(8.0)
        node.watch_sensors()
        wall, sim = time.monotonic(), node.now()
        rounds = node.rounds(args.rounds)
        listeners = sorted(node.listeners())
        report = {
            "seed": args.seed,
            "rounds": rounds,
            "programs_told_where_the_boxes_are": listeners,
            "collisions": node.collisions,
            "camera": node.sensor_report(),
            "real_time_factor": round((node.now() - sim) / (time.monotonic() - wall), 2),
            "robot_said": node.said,
            "crashed_processes": simulation.crashed(),
        }
        node.save_images(args.out)
    finally:
        leave(node)
        simulation.stop()
    report["passed"] = set(listeners) <= MAY_LISTEN and judge.run_passed(
        [r["ok"] for r in rounds],
        report["collisions"],
        report["crashed_processes"],
        [],
        report["camera"]["blind"],
    )
    (args.out / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(f"delivered {sum(r['ok'] for r in rounds)} of {len(rounds)}")
    print(f"passed={report['passed']} told={listeners} rtf={report['real_time_factor']}")
    raise SystemExit(0 if report["passed"] else 1)
