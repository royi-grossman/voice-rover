"""Box after box to the same area: does a straight pile grow there, and does it stand?

    ros2 run rover_benchmark pile_check --out out/pile
    ros2 run rover_benchmark pile_check --mixed --out out/pile_mixed
    ros2 run rover_benchmark pile_check --mixed --standing 16 --behind --out out/last_four

27 boxes of one size, 3 x 3 x 3, or 20 of three sizes. They wait behind the wall of the hall, and
whenever the robot leaves with one, the next is put on the table, as a feeder would do it. The
robot is told what a person would tell it, one order for each box. Where the boxes really are
comes from the simulator and is used to feed and to judge only.
"""

import argparse
import json
import math
import random
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory

from rover_arm import kinematics, piling
from rover_arm.approach import Pose
from rover_benchmark import judge, room
from rover_benchmark.arm_check import HANDLING, ArmCheck
from rover_benchmark.scenario import StepFailed
from rover_benchmark.sim import Simulation, finish, leave
from rover_gazebo import layout as layout_lib
from rover_interfaces.msg import VoiceCommand
from rover_stacking import pile

PLACE = "area b"
START = {"x": -3.2, "y": -6.55, "yaw": -1.5708}  # 1 m in front of the table
MIXED = {  # large and heavy, middle, small: laid over arm.yaml. All carry tape of their own colour
    "items.sides": [0.15, 0.12, 0.09],
    "items.heights": [0.10, 0.10, 0.12],
    "items.weights": [0.9, 0.6, 0.35],
    "pile": [6, 8, 6],
}
BEHIND = {"x": 3.6, "y": -6.9, "yaw": 3.0}  # from here it sees the back of the sign at once
# And a board before the front, so that it knows the place by its back only, and builds there.
BOARD = {"ahead": 0.06, "size": [0.02, 0.42, 0.8]}
ALONG, TURN = 0.08, 0.2  # m and rad: so far beside the middle of the table a box is put, at most


def feed(slots: list, arm: dict, mixed: bool) -> list[int]:
    """The kind of every box, in the order of the slots. Boxes of one size take turns in colour, so
    that the next one never has the colour of its neighbour."""
    if mixed:
        kinds = list(zip(arm["items.sides"], arm["items.heights"], strict=True))
        return [kinds.index((slot.size[0], slot.size[2])) for slot in slots]
    side, _, height = slots[0].size
    pitch = side + pile.GAP
    return [round(s.x / pitch + s.y / pitch + s.z / height) % 3 for s in slots]


def stock(layout: dict, kinds: list[int], arm: dict) -> list[dict]:
    """The boxes, waiting in rows outside of the hall."""
    items = []
    for i, kind in enumerate(kinds):
        look, side = layout["items"][kind], arm["items.sides"][kind]
        x, y = -4.0 + 0.4 * (i % 14), -layout["size"][1] / 2 - 0.4 - 0.4 * (i // 14)
        items.append(
            {"id": look["id"], "name": f"{look['name']} {i + 1}", "colour": look["colour"],
             "size": [side, side, arm["items.heights"][kind]], "mass": arm["items.weights"][kind],
             "pose": [x, y, 0.0, 0.0]}
        )  # fmt: skip
    return items


def board(sign: list[float]) -> dict:
    x, y, yaw = sign
    at = [x - BOARD["ahead"] * math.cos(yaw), y - BOARD["ahead"] * math.sin(yaw), yaw]
    return {"name": "board", "pose": at, "size": BOARD["size"]}


def before(sign: list[float], behind: bool) -> pile.Frame:
    """The painted square on one side of a sign."""
    x, y, yaw = sign
    way = yaw + math.pi * behind
    return pile.Frame(x - 0.55 * math.cos(way), y - 0.55 * math.sin(way), way)


def moved(old: dict[str, tuple], new: dict[str, tuple]) -> dict[str, list[float]]:
    """Boxes that are somewhere else: by how many mm and degrees."""
    result = {}
    for name in old.keys() & new.keys():
        far = 1000 * math.dist(old[name][:3], new[name][:3])
        turned = abs(math.degrees(math.remainder(new[name][3] - old[name][3], math.tau)))
        if far > 1.0 or turned > 0.5:
            result[name] = [round(far, 1), round(turned, 1)]
    return result


def score(slots: list, square: pile.Frame, stands: dict[str, tuple]) -> dict:
    """How straight the pile is. `stands`: x, y, z of the underside, yaw and tilt in degrees.

    The frame of the pile is the one that fits all boxes best. How far that is from the square on
    the floor is told apart from how far every box is from its slot.
    """
    seen = [s[:4] for s in stands.values()]
    frame, _ = pile.fit(square, slots, seen)
    frame, _ = pile.fit(frame, slots, seen)
    away, turned, taken = {}, {}, {}
    for name, (x, y, z, yaw, _) in stands.items():
        spot = (*frame.into(x, y), z)
        i = min(
            range(len(slots)), key=lambda i: math.dist((slots[i].x, slots[i].y, slots[i].z), spot)
        )
        away[name] = math.dist((slots[i].x, slots[i].y, slots[i].z), spot)
        turned[name] = abs(math.degrees(math.remainder(yaw - frame.yaw, math.pi / 2)))
        taken.setdefault(i, []).append(spot)
    gaps = []
    for i, j in ((i, j) for i in taken for j in taken if i != j):
        a, b = slots[i], slots[j]
        for this, other in ((0, 1), (1, 0)):
            p, q = ((s.x, s.y) for s in (a, b))
            level = abs(a.z - b.z) < 0.01 and abs(p[other] - q[other]) < 0.02
            wide = (a.size[this] + b.size[this]) / 2
            if level and 0 < q[this] - p[this] < wide + 0.03:
                gaps.append(taken[j][0][this] - taken[i][0][this] - wide)
    return {
        "boxes": len(stands),
        "slots_taken": len(taken),
        "largest_tilt_deg": round(max(s[4] for s in stands.values()), 1),
        "furthest_from_slot_mm": round(max(away.values()) * 1000, 1),
        "mean_from_slot_mm": round(float(np.mean(list(away.values()))) * 1000, 1),
        "largest_turn_deg": round(max(turned.values()), 1),
        "gaps_mm": [round(f(gaps) * 1000, 1) for f in (min, max)] if gaps else [],
        "pile_from_square_mm": round(math.dist((frame.x, frame.y), (square.x, square.y)) * 1000, 1),
        "pile_turned_deg": round(
            abs(math.degrees(math.remainder(frame.yaw - square.yaw, math.pi / 2))), 1
        ),
    }


class PileCheck(ArmCheck):
    def __init__(self, layout: dict, slots: list, seed: int):
        super().__init__(layout)
        self.random, self.slots = random.Random(seed), slots
        (self.table,) = layout_lib.stations(layout)
        self.sizes = {i["name"]: layout_lib.item_size(i) for i in layout["items"]}
        self.placed = []
        self.way: list[tuple] = []  # of the arm beside the pile, see closest()

    def on_joints(self, msg):
        super().on_joints(msg)
        name = getattr(self, "under_way", None)
        if not (name and self.truth and self.placed and self.status):
            return
        x, y = self.items[self.placed[0]][:2]
        if self.status.state == HANDLING and math.dist(self.truth[:2], (x, y)) < 1.5:
            joints = dict(zip(msg.name, msg.position, strict=True))
            joints = tuple(joints[j] for j in kinematics.JOINTS)
            self.way.append((joints, tuple(self.truth[:3]), self.items[name], self.turns[name]))

    def closest(self, name: str, stands: dict[str, tuple]) -> list | None:
        """The smallest room between the arm, with the box in its hand, and the highest boxes."""
        tops = {n: s[2] + self.heights[n] for n, s in stands.items() if n != name}
        high = [
            (n, room.corners(*stands[n][:2], stands[n][3], self.sizes[n]), top)
            for n, top in tops.items()
            if top > max(tops.values()) - 0.01
        ]
        found = []
        for joints, robot, (x, y, z, _), yaw in self.way if high else []:
            robot = Pose(*robot)
            tx, ty, tz = kinematics.position(joints)
            moving = room.parts(joints, robot)
            lid = z + self.heights[name]
            if math.dist(robot.out(tx, ty), (x, y)) < 0.03 and abs(tz - lid) < 0.03:
                moving.append(("carried", room.corners(x, y, yaw, self.sizes[name]), z))
            found.append(room.room(moving, high))
        if not found:
            return None
        far, part, other = min(found)
        return [round(1000 * float(far), 1), part, other]

    def feed(self, name: str) -> None:
        t, side = self.table, self.sizes[name][0]
        ahead = t.size_x / 2 - max(layout_lib.ITEM_INSET, side / 2 + 0.015)
        along = self.random.uniform(-ALONG, ALONG)
        c, s = math.cos(t.yaw), math.sin(t.yaw)
        turn = self.random.uniform(-TURN, TURN)
        self.move_item(name, t.x + ahead * c - along * s, t.y + ahead * s + along * c, t.size_z,
                       t.yaw + turn)  # fmt: skip

    def stands(self) -> dict[str, tuple]:
        """Where the boxes are that were brought."""
        result = {}
        for name in self.placed:
            x, y, z, up = self.items[name]
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, up))))
            result[name] = (x, y, z, self.turns[name], tilt)
        return result

    def square(self) -> pile.Frame:
        """The painted square before the sign, on the side where the boxes are."""
        sign = next(s for s in self.layout["signs"] if s["name"] == PLACE)["pose"]
        sides = [before(sign, behind) for behind in (False, True)]
        first = self.items[self.placed[0]]
        return min(sides, key=lambda f: math.dist((f.x, f.y), first[:2]))

    def run(self, names: list[str], number: int, standing: int = 0, behind: bool = False):
        """`standing`: so many already stand in their slots at the start, `behind` the sign or on
        the side the robot comes to first."""
        for name, slot in zip(names[:standing], self.slots, strict=False):
            t = next(s for s in self.layout["signs"] if s["name"] == PLACE)["pose"]
            frame = before(t, behind)
            self.move_item(name, *frame.out(slot.x, slot.y), slot.z, frame.yaw)
            self.placed.append(name)
            self.wait(0.3)
        names = names[standing:]
        self.feed(names[0])
        if behind:
            since = len(self.statuses)
            self.say(f"go to {self.table.name}", VoiceCommand.GO_TO, self.table.name)
            self.await_arrival(self.table.name, since)
        self.spin_until(lambda: self.heard_since(0, "pick-up table"), 20.0)
        self.wait(1.0)
        results = []
        for i, name in enumerate(names[:number]):
            self.largest_tilts()
            began, stood = self.now(), self.stands()
            self.way.clear()
            following = names[i + 1] if i + 1 < number else None
            try:
                result = self.deliver_and_feed(name, following, self.slots[standing + i].z)
            except StepFailed as failure:
                at = [round(v, 3) for v in self.items[name]]
                result = {"ok": False, "why": str(failure), "x_y_height_up": at}
            result["moved_mm_deg"] = moved(stood, self.stands())
            result["least_room_mm"] = self.closest(name, stood)
            result["ok"] = result["ok"] and max(self.largest_tilts().values()) <= judge.MAX_TILT
            results.append({"box": name, **result, "seconds": round(self.now() - began, 1)})
            print(json.dumps(results[-1]), flush=True)
            if "why" in result:
                break
        return results

    def deliver_and_feed(self, name: str, following: str | None, on: float) -> dict:
        """The next box appears on the table when the robot is on its way with this one."""
        self.under_way, self.following = name, following
        called = name.rsplit(" ", 1)[0]
        result = self.deliver(name, PLACE, called, on)
        self.placed.append(name)
        return result

    def spin_until(self, condition, sim_timeout: float) -> bool:
        def both() -> bool:
            if getattr(self, "following", None) and self.truth and self.status:
                table = self.table.x, self.table.y
                # The robot, and the box before this one with it.
                gone = min(
                    math.dist(self.truth[:2], table),
                    math.dist(self.items[self.under_way][:2], table),
                )
                if gone > 2.5 and self.status.state != HANDLING:
                    name, self.following = self.following, None
                    self.feed(name)
            return condition()

        return super().spin_until(both, sim_timeout)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("out/pile_check"))
    parser.add_argument("--mixed", action="store_true", help="three sizes instead of one")
    parser.add_argument("--boxes", type=int, default=99, help="stop after so many")
    parser.add_argument(
        "--standing",
        type=int,
        default=0,
        help="start with so many already in the pile, to try the last ones only",
    )
    parser.add_argument(
        "--behind", action="store_true", help="the front of the sign is covered: build behind it"
    )
    parser.add_argument("--seed", type=int, default=1, help="odometry noise, and how boxes are fed")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    config = Path(get_package_share_directory("rover_arm")) / "config/arm.yaml"
    arm = next(iter(yaml.safe_load(config.read_text()).values()))["ros__parameters"]
    if args.mixed:
        arm |= MIXED
        config = (args.out / "boxes.yaml").resolve()
        config.write_text(yaml.safe_dump({"/**": {"ros__parameters": MIXED}}))
    wanted = ("items.sides", "items.heights", "items.weights", "pile", "pile_height",
              "pile_width")  # fmt: skip
    slots = piling.plan(*(arm[key] for key in wanted))

    layout = layout_lib.load(
        layout_lib.find("warehouse", Path(get_package_share_directory("rover_gazebo")))
    )
    layout["start"] = BEHIND if args.behind else START
    if args.behind:
        layout["racks"].append(
            board(next(s for s in layout["signs"] if s["name"] == PLACE)["pose"])
        )
    layout["items"] = stock(layout, feed(slots, arm, args.mixed), arm)
    layout_file = (args.out / "layout.yaml").resolve()
    layout_file.write_text(yaml.safe_dump(layout))

    simulation = Simulation(
        args.out / "launch.log",
        "arm:=true",
        "rosbridge:=false",
        "people:=false",
        f"seed:={args.seed}",
        f"layout:={layout_file}",
        f"arm_config:={config}",
    )
    rclpy.init()
    node = None
    try:
        node = PileCheck(layout, slots, args.seed)
        node.await_robot()
        wall, sim = time.monotonic(), node.now()
        number = min(args.boxes, len(slots) - args.standing)
        steps = node.run([i["name"] for i in layout["items"]], number, args.standing, args.behind)
        node.wait(3.0)
        stands = node.stands()
        report = {
            "seed": args.seed,
            "steps": steps,
            "pile": score(slots, node.square(), stands) if stands else {},
            "collisions": node.collisions,
            "camera": node.sensor_report(),
            "real_time_factor": round((node.now() - sim) / (time.monotonic() - wall), 2),
            "driven_m": round(node.driven, 1),
            "stands": {name: [round(v, 4) for v in spot] for name, spot in stands.items()},
            "crashed_processes": simulation.crashed(),
        }
        node.save_images(args.out)
    finally:
        leave(node)
        simulation.stop()
    report["passed"] = judge.run_passed(
        [
            len(steps) == number,
            *(s["ok"] for s in steps),
            judge.straight(report["pile"], args.mixed),
        ],
        report["collisions"],
        report["crashed_processes"],
        [],
        report["camera"]["blind"],
    )
    (args.out / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report["pile"]))
    print(f"passed={report['passed']} real_time_factor={report['real_time_factor']}")
    finish(report["passed"])


if __name__ == "__main__":
    main()
