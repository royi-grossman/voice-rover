"""Box after box to the same area: do straight piles grow there, and do they stand?

    ros2 run rover_benchmark pile_check --out out/pile
    ros2 run rover_benchmark pile_check --mixed --out out/pile_mixed
    ros2 run rover_benchmark yard_check --standing 100 --out out/yard_100

27 boxes of one size, or 20 of three sizes in any order. `yard_check` begins with so many boxes in
the area as if the robot had been switched off meanwhile, and brings about 15 more: as many as it
takes to finish a pile and to begin the next. The boxes wait behind the wall of the hall, and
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
from rover_interfaces.msg import MissionStatus, VoiceCommand
from rover_stacking import pile, yard

PLACE = "area b"
START = {"x": -3.2, "y": -6.55, "yaw": -1.5708}  # 1 m in front of the table
MIXED = {  # large and heavy, middle, small: laid over arm.yaml. All carry tape of their own colour
    "items.sides": [0.15, 0.12, 0.09],
    "items.heights": [0.10, 0.10, 0.12],
    "items.weights": [0.9, 0.6, 0.35],
}
COUNTS = [6, 8, 6]  # of each of these
SAME = 27  # of one size
AT_AREA, READY = 11.0, 12.0  # s, at the area and until it has a box and may drive off
NEAR = 0.6  # m around a slot: the boxes the arm may come close to
ALONG, TURN = 0.08, 0.2  # m and rad: so far beside the middle of the table a box is put, at most


def planned(arm: dict, kinds: list[int]) -> list[pile.Slot]:
    """The slots for boxes of these kinds, one after the other, before a wall and nothing else."""
    sizes = arm["items.sides"], arm["items.heights"], arm["items.weights"]
    boxes = [
        pile.Box(side, side, height, weight) for side, height, weight in zip(*sizes, strict=True)
    ]
    y = np.arange(-4, 4, 0.03)
    floor = yard.Floor(np.column_stack((np.full_like(y, 0.6), y)))
    new = piling.new_yard(*sizes, arm["pile_height"])
    return yard.plan([boxes[kind] for kind in kinds], new, floor).slots


def shuffled(seed: int) -> list[int]:
    """The kinds of the boxes in any order."""
    kinds = [kind for kind, count in enumerate(COUNTS) for _ in range(count)]
    random.Random(seed).shuffle(kinds)
    return kinds


def colours(slots: list[pile.Slot]) -> list[int]:
    """Boxes of one size take turns in colour, so that the next one never has the colour of its
    neighbour."""
    side, _, height = slots[0].size
    pitch = side + pile.GAP
    return [round(s.x / pitch + s.y / pitch + s.z / height) % 3 for s in slots]


def boxes_for(standing: int, arm: dict) -> int:
    """How many finish a pile and begin the next, but at least 15."""
    if not standing:
        return 15
    slots = planned(arm, [0] * (standing + 60))
    begun = (i for i in range(standing + 1, len(slots)) if slots[i].z < slots[i - 1].z)
    return max(15, next(begun) + 3 - standing)


def stock(layout: dict, kinds: list[int], arm: dict) -> list[dict]:
    """The boxes, waiting in rows outside of the hall."""
    items = []
    for i, kind in enumerate(kinds):
        look, side = layout["items"][kind], arm["items.sides"][kind]
        x, y = -4.0 + 0.25 * (i % 24), -layout["size"][1] / 2 - 0.4 - 0.25 * (i // 24)
        items.append(
            {"id": look["id"], "name": f"{look['name']} {i + 1}", "colour": look["colour"],
             "size": [side, side, arm["items.heights"][kind]], "mass": arm["items.weights"][kind],
             "pose": [x, y, 0.0, 0.0]}
        )  # fmt: skip
    return items


def square(layout: dict) -> pile.Frame:
    """The painted square before the sign. Its x goes towards the sign."""
    sign = next(s for s in layout["signs"] if s["name"] == PLACE)
    ((x, y),) = layout_lib.before(sign, 0.55)
    return pile.Frame(x, y, sign["pose"][2] + math.pi)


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
        self.ends = math.inf  # by the clock on the wall, see spin_until()
        self.way: list[tuple] = []  # of the arm beside the pile, see closest()
        self.nearest: list[dict] = []  # the posture in which it was nearest, for every box

    def on_joints(self, msg):
        super().on_joints(msg)
        name = getattr(self, "under_way", None)
        if not (name and self.truth and self.placed and self.status):
            return
        middle = square(self.layout)
        near = math.dist(self.truth[:2], (middle.x, middle.y)) < 1.8
        if self.status.state == HANDLING and near:
            joints = dict(zip(msg.name, msg.position, strict=True))
            joints = tuple(joints[j] for j in kinematics.JOINTS)
            self.way.append((joints, tuple(self.truth[:3]), self.items[name], self.turns[name]))

    def closest(self, name: str, stands: dict[str, tuple]) -> dict:
        """The smallest room between the arm, with the box in its hand, and the highest boxes. For
        its cable, which is soft and not solid in the simulator, separately."""
        at = self.items[name][:2]
        tops = {n: s[2] + self.heights[n] for n, s in stands.items() if n != name}
        high = [
            (n, *stands[n][:2], stands[n][3], self.sizes[n], top)
            for n, top in tops.items()
            if top > max(tops.values()) - 0.01 and math.dist(stands[n][:2], at) < NEAR
        ]
        found = {"least_room_mm": [], "cable_room_mm": []}
        for joints, robot, (x, y, z, _), yaw in self.way if high else []:
            robot = Pose(*robot)
            tx, ty, tz = kinematics.position(joints)
            moving = room.parts(joints, robot)
            lid = z + self.heights[name]
            if math.dist(robot.out(tx, ty), (x, y)) < 0.03 and abs(tz - lid) < 0.03:
                moving = np.vstack((moving, room.carried(x, y, z, yaw, self.sizes[name])))
            for of, ways in found.items():
                ways.append((*room.least(moving, high, of[0] == "c"), joints, robot, z))
        for of, ways in found.items():
            if not ways:
                found[of] = None
                continue
            far, part, other, joints, robot, z = min(ways, key=lambda f: f[0])
            self.nearest.append(
                {"joints": joints, "robot": (robot.x, robot.y, robot.yaw), "underside": z}
                | {"box": name, "part": part, "other": other, "mm": 1000 * far, "at": stands[other]}
            )
            found[of] = [round(1000 * far, 1), part, other]
        return found

    def off_target(self, item: str, place: str) -> tuple[float, float]:
        """From the nearest slot, by the paint on the floor. How far from where the others say it
        should be the score tells."""
        _, turned = super().off_target(item, place)
        x, y = square(self.layout).into(*self.items[item][:2])
        return round(min(math.dist((s.x, s.y), (x, y)) for s in self.slots), 3), turned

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

    def run(self, names: list[str], number: int, standing: int = 0, together: bool = False):
        """`standing`: so many already stand in their slots at the start. `together`: one order."""
        frame = square(self.layout)
        for name, slot in zip(names[:standing], self.slots, strict=False):
            self.move_item(name, *frame.out(slot.x, slot.y), slot.z, frame.yaw)
            self.placed.append(name)
            self.wait(0.1)
        self.wait(1.0)
        self.at_start = self.stands()
        names = names[standing:]
        self.feed(names[0])
        self.spin_until(lambda: self.heard_since(0, "pick-up table"), 20.0)
        self.wait(1.0)
        if together:
            return self.bring_all(names[:number])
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
            result |= self.closest(name, stood)
            result["ok"] = result["ok"] and max(self.largest_tilts().values()) <= judge.MAX_TILT
            results.append({"box": name, **result, "seconds": round(self.now() - began, 1)})
            print(json.dumps(results[-1]), flush=True)
            if "why" in result:
                break
        return results

    def bring_all(self, names: list[str]) -> list[dict]:
        """One order for all of them. The robot has to go on by itself and to notice the end."""
        since, said = len(self.statuses), len(self.said)
        self.say(f"put all the boxes in {PLACE}", VoiceCommand.DELIVER, PLACE)
        results = []
        for i, name in enumerate(names):
            began, stood = self.now(), self.stands()
            self.under_way = name
            self.following = names[i + 1] if i + 1 < len(names) else None
            there = f"the {name.rsplit(' ', 1)[0]} is at"

            def brought(count=i + 1) -> bool:
                texts = [text for _, text in self.said[said:]]
                return sum(" box is at " in text for text in texts) >= count or self.failed(since)

            brought = self.spin_until(brought, 400.0) and not self.failed(since)
            result = {"box": name, "ok": brought and self.heard_since(said, there)}
            result["moved_mm_deg"] = moved(stood, self.stands())
            results.append({**result, "seconds": round(self.now() - began, 1)})
            print(json.dumps(results[-1]), flush=True)
            if not brought:
                return results
            self.placed.append(name)
        ended = self.spin_until(lambda: self.status.state == MissionStatus.SUCCEEDED, 120.0)
        noticed = ended and self.heard_since(said, "the table is empty")
        results[-1]["ok"] &= noticed
        print(f"after the last box: {self.said[-1][1]}", flush=True)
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
            if time.monotonic() > self.ends:
                self.ends = math.inf  # once: the last look at all boxes comes after it
                raise StepFailed("the time for the check is over")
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


def late(steps: list[dict], what: str, limit: float) -> int:
    return sum(step[what] > limit for step in steps if what in step)


def main(name: str = "pile_check") -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path(f"out/{name}"))
    parser.add_argument("--mixed", action="store_true", help="three sizes instead of one")
    parser.add_argument("--all", action="store_true", help="one order for all of them")
    parser.add_argument("--boxes", type=int, help="bring so many")
    parser.add_argument("--standing", type=int, default=0, help="so many are there already")
    parser.add_argument("--minutes", type=float, default=math.inf, help="then it ends and reports")
    parser.add_argument("--seed", type=int, default=1, help="odometry noise, and how boxes are fed")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    config = Path(get_package_share_directory("rover_arm")) / "config/arm.yaml"
    arm = next(iter(yaml.safe_load(config.read_text()).values()))["ros__parameters"]
    if args.mixed:
        arm |= MIXED
        config = (args.out / "boxes.yaml").resolve()
        config.write_text(yaml.safe_dump({"/**": {"ros__parameters": MIXED}}))
        kinds = shuffled(args.seed)
        number = min(args.boxes or len(kinds), len(kinds) - args.standing)
        kinds = kinds[: args.standing + number]
        slots = planned(arm, kinds)
    else:
        usual = boxes_for(args.standing, arm) if name == "yard_check" else SAME - args.standing
        number = args.boxes or usual
        slots = planned(arm, [0] * (args.standing + number))
        kinds = colours(slots)

    layout = layout_lib.load(
        layout_lib.find("warehouse", Path(get_package_share_directory("rover_gazebo")))
    )
    layout["start"] = START
    layout["items"] = stock(layout, kinds, arm)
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
        node.ends = wall + 60 * args.minutes
        steps = node.run([i["name"] for i in layout["items"]], number, args.standing, args.all)
        node.wait(3.0)
        stands = node.stands()
        shoved = moved(node.at_start, stands)
        report = {
            "standing_at_start": args.standing,
            "of_these_moved_mm_deg": shoved,
            # With one order for all of them nobody takes the times.
            "not_ready_within_12_s": late(steps, "ready_s", READY),
            "not_done_at_area_within_11_s": late(steps, "place_s", AT_AREA),
            "seed": args.seed,
            "steps": steps,
            "nearest_postures": getattr(node, "nearest", []),
            "pile": score(slots, square(layout), stands) if stands else {},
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
            all(far <= judge.MAX_MOVED for far, _ in shoved.values()),
        ],
        report["collisions"],
        report["crashed_processes"],
        [],
        report["camera"]["blind"],
    )
    (args.out / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report["pile"]))
    print({key: value for key, value in report.items() if key.startswith(("not_", "of_these"))})
    print(f"passed={report['passed']} real_time_factor={report['real_time_factor']}")
    finish(report["passed"])


def yard_check() -> None:
    main("yard_check")


if __name__ == "__main__":
    main()
