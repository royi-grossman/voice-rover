"""Somebody meddles with the boxes: does the arm notice, look again and still deliver?

    ros2 run rover_benchmark arm_surprise --seed 1 --out out/arm_surprise

Boxes are moved with the simulator's pose service. The robot is never told: this program publishes
nothing but the commands a person would give. Four deliveries, each spoilt in another way:

1. the box is moved while the robot is about to look, and again after it has looked;
2. the cups lose it while the arm lifts it, and it is put back on the table;
3. it is taken away on the way and put on the floor beside the robot;
4. it is moved after the look, and "stop" is said while the robot tries again.
"""

import argparse
import json
import math
import random
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_pb2 import Pose
from gz.transport13 import Node as GzNode
from rclpy.qos import DurabilityPolicy, QoSProfile

from rover_benchmark import judge
from rover_benchmark.arm_check import HANDLING, ArmCheck
from rover_benchmark.scenario import EXPLORING, NAVIGATING, StepFailed
from rover_benchmark.sim import Simulation, finish, leave
from rover_gazebo import layout as layout_lib
from rover_interfaces.action import HandleBox
from rover_interfaces.msg import ArmState, MissionStatus, VoiceCommand

PLACE = "area b"
OTHER_PLACE = "charging station"  # in front of one sign there is room for two boxes, not three
APART = 0.16  # m between the middles of two boxes on the table, as in the box placer
MAX_TURN = 0.5  # rad


class Meddler(ArmCheck):
    def __init__(self, layout: dict, seed: int):
        super().__init__(layout)
        self.gz = GzNode()
        self.valve = self.gz.advertise("/sim/suction/valve", Boolean)
        self.random = random.Random(seed)
        (self.table,) = layout_lib.stations(layout)
        self.moves = []
        self.held = ""
        self.changes = []  # what the box was doing whenever it was gripped or let go
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(ArmState, "arm/state", self.on_arm, latched)
        self.stage = ""  # what the robot says it is doing with its arm
        self.create_subscription(
            HandleBox.Impl.FeedbackMessage, "arm/handle/_action/feedback", self.on_stage, 10
        )

    def on_stage(self, msg) -> None:
        self.stage = msg.feedback.stage

    def on_arm(self, msg: ArmState) -> None:
        """A note for the report: how the box stood when the cups took hold of it or let go."""
        item = msg.holding or self.held
        if msg.holding != self.held:
            _, _, height, up = self.items[item]
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, up))))
            what = "gripped" if msg.holding else "let go"
            self.changes.append([self.stamp(), item, what, round(height, 3), round(tilt, 1)])
        self.held = msg.holding

    def put(self, item: str, x: float, y: float, z: float, yaw: float) -> None:
        if self.held == item:  # the valve shuts behind the robot's back, as when a hose comes off
            self.valve.publish(Boolean(data=False))
            self.wait(0.3)
        pose = Pose(name=item.replace(" ", "_"))
        pose.position.x, pose.position.y = x, y
        pose.position.z = z + layout_lib.ITEM_SIZE[2] / 2 + 0.002
        pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        ok, reply = self.gz.request("/world/warehouse/set_pose", pose, Pose, Boolean, 2000)
        if not (ok and reply.data):
            raise RuntimeError(f"the simulator did not move the {item}")
        self.moves.append([self.stamp(), item, round(x, 2), round(y, 2), round(z, 2)])
        print(f"[{self.stamp():7.1f}] (somebody moves the {item})", flush=True)

    def move_on_table(self, item: str, least: float = 0.09) -> None:
        """To a random free spot within reach, at least one box width from where it was."""
        t = self.table
        c, s = math.cos(t.yaw), math.sin(t.yaw)
        x0, y0, *_ = self.items[item]
        others = [p for name, p in self.items.items() if name != item]
        for _ in range(500):
            ahead = t.size_x / 2 - self.random.uniform(0.065, 0.11)
            along = self.random.uniform(-0.3, 0.3)
            x, y = t.x + ahead * c - along * s, t.y + ahead * s + along * c
            if math.hypot(x - x0, y - y0) < least:
                continue
            if all(math.hypot(x - p[0], y - p[1]) > APART for p in others):
                turn = self.random.uniform(-MAX_TURN, MAX_TURN)
                return self.put(item, x, y, t.size_z, t.yaw + turn)
        raise StepFailed("no free spot on the table to move the box to")

    def put_beside_robot(self, item: str) -> None:
        """Upright on the floor, 0.9 to 1.1 m away, clear of everything that stands there."""
        x, y, yaw = self.truth
        for _ in range(500):
            angle = yaw + self.random.uniform(-math.pi, math.pi)
            distance = self.random.uniform(0.9, 1.1)
            px, py = x + distance * math.cos(angle), y + distance * math.sin(angle)
            if min(box.distance(px, py) for box in self.boxes) > 0.7:
                return self.put(item, px, py, 0.0, self.random.uniform(-math.pi, math.pi))
        raise StepFailed("no free spot on the floor to move the box to")

    def tidy(self) -> list[str]:
        """After a failed step: every step starts with standing boxes and an empty hand."""
        done = []
        if self.held:
            done.append(f"told the robot to put down the {self.held}")
            self.say("put it down", VoiceCommand.DELIVER)
            self.spin_until(lambda: not self.held and self.status.state != HANDLING, 90)
            self.wait(3.0)
        homes = layout_lib.item_poses(self.layout)
        for item, (_, _, _, up) in list(self.items.items()):
            if up < 0.9:
                done.append(f"set the {item} upright")
                self.put(item, *homes[item])
                self.wait(1.0)
        return done

    # -- moments, seen from outside ---------------------------------------------------------------

    def await_(self, what: str, condition, timeout: float, since: int) -> None:
        if not self.spin_until(lambda: condition() or self.failed(since), timeout):
            raise StepFailed(f"{what}: nothing for {timeout:.0f} s")
        if self.failed(since):
            raise StepFailed(f"{what}: {self.said[-1][1]}")

    def at_table(self) -> bool:
        """The robot has looked, by its own account, and stands where the arm reaches the box."""
        looked = self.stage in ("approaching", "gripping")
        return looked and self.table.distance(*self.truth[:2]) < 0.85 and self.still()

    def under_way(self) -> bool:
        """Also while it still looks for the place, with the box in its grip."""
        return self.status.state in (NAVIGATING, EXPLORING)

    def tries(self, said: int) -> int:
        return sum("looking again" in t.lower() or "on the table" in t for _, t in self.said[said:])

    def deliver_spoilt(self, item: str, spoil, place: str = PLACE) -> dict:
        since, said = len(self.statuses), len(self.said)
        self.say(f"bring the {item} to {place}", VoiceCommand.DELIVER, place)
        self.await_(
            "to the table", lambda: self.status.state == HANDLING, self.search_timeout, since
        )
        spoil(item, since)
        noticed_from, moved = len(self.said), self.now()
        self.await_("noticing", lambda: self.tries(noticed_from) > 0, 90, since)
        noticed = self.said[-1]
        done = MissionStatus.SUCCEEDED
        self.await_("delivery", lambda: self.status.state == done, self.search_timeout, since)
        self.wait(2.0)
        x, y, height, up = self.items[item]
        last = [c[2:] for c in self.changes if c[1] == item][-2:]
        off = min(math.hypot(x - a, y - b) for a, b in self.wanted(place))
        return {
            "ok": height < 0.01 and up > 0.99 and off <= judge.PLACED_WITHIN,
            "noticed_after_s": round(noticed[0] - moved, 1),
            "said": noticed[1],
            "retries": self.tries(said),
            "off_target_m": round(off, 3),
            "standing_upright": height < 0.01 and up > 0.99,
            "grip_and_release_height_m_tilt_deg": last,
        }

    # -- the four surprises ----------------------------------------------------------------------

    def before_and_after_the_look(self, item: str, since: int) -> None:
        self.move_on_table(item)
        self.after_the_look(item, since)

    def after_the_look(self, item: str, since: int) -> None:
        self.stage = ""
        self.await_("driving up", self.at_table, 90, since)
        self.move_on_table(item)

    def while_lifting(self, item: str, since: int) -> None:
        self.await_("lifting", lambda: self.items[item][2] > self.table.size_z + 0.04, 120, since)
        self.move_on_table(item)

    def while_driving(self, item: str, since: int) -> None:
        self.await_("setting off", self.under_way, 180, since)
        start = self.driven
        self.await_("driving", lambda: self.driven - start > 1.2, 60, since)
        self.put_beside_robot(item)

    def stop_during_the_retry(self, item: str) -> dict:
        since, said = len(self.statuses), len(self.said)
        self.move_on_table(item)
        self.say(f"bring the {item} to {PLACE}", VoiceCommand.DELIVER, PLACE)
        self.wait(1.0)
        if self.heard_since(said, "still holding"):
            raise StepFailed("the robot still holds the box of the step before")
        self.await_(
            "to the table", lambda: self.status.state == HANDLING, self.search_timeout, since
        )
        self.after_the_look(item, since)
        said = len(self.said)
        self.await_("noticing", lambda: self.tries(said) > 0, 90, since)
        wait = self.random.uniform(0.5, 12.0)
        self.wait(wait)
        self.await_("moving", lambda: self.arm_speed > 0.1 or not self.still(), 60, since)
        ended = self.say("stop", VoiceCommand.STOP)
        stopped = self.spin_until(lambda: self.arm_speed < 0.02 and self.still(), 10)
        reaction = self.now() - ended
        frozen, place = self.arm_joints, self.truth
        self.wait(6.0)
        drift = max(abs(a - b) for a, b in zip(frozen, self.arm_joints, strict=True))
        moved = math.dist(place[:2], self.truth[:2])
        idle = self.status.state == MissionStatus.IDLE
        return {
            "ok": stopped and idle and reaction <= judge.MAX_STOP_REACTION and drift < 0.01
            and moved < 0.02,
            "said_after_s": round(wait, 1),
            "still_after_s": round(reaction, 2),
            "arm_drift_rad": round(drift, 4),
            "base_moved_m": round(moved, 3),
        }  # fmt: skip

    def run_surprises(self, only: list[int]) -> list[dict]:
        steps = [
            ("moved before and after the look",
             lambda: self.deliver_spoilt("red box", self.before_and_after_the_look)),
            ("lost while lifting",
             lambda: self.deliver_spoilt("blue box", self.while_lifting)),
            ("lost while driving",
             lambda: self.deliver_spoilt("green box", self.while_driving, OTHER_PLACE)),
            ("stop during a retry", lambda: self.stop_during_the_retry("red box")),
        ]  # fmt: skip
        results = []
        for number, (name, step) in enumerate(steps, start=1):
            if number not in only:
                continue
            print(f"=== {name}", flush=True)
            tidied = self.tidy()
            self.largest_tilts()
            started = self.now()
            try:
                result = step()
            except StepFailed as failure:
                boxes = {i: [round(v, 2) for v in p] for i, p in self.items.items()}
                result = {"ok": False, "why": str(failure), "boxes_x_y_height_up": boxes}
                self.send_text("stop")
                self.wait(3.0)
            tilts = result["largest_tilt_deg"] = self.largest_tilts()
            result["ok"] = result["ok"] and max(tilts.values(), default=0.0) <= judge.MAX_TILT
            if tidied:
                result["before"] = tidied
            results.append({"step": name, **result, "seconds": round(self.now() - started, 1)})
            print(json.dumps(results[-1]), flush=True)
        return results


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("out/arm_surprise"))
    parser.add_argument("--seed", type=int, default=1, help="of the moves and the sensor noise")
    parser.add_argument("--only", type=int, nargs="*", default=[1, 2, 3, 4])
    parser.add_argument("--no-people", action="store_true")
    parser.add_argument("--quality", choices=("low", "high"), default="low")
    parser.add_argument("--layout", type=Path)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    share = Path(get_package_share_directory("rover_gazebo"))
    layout_file = (args.layout or share / "config/warehouse.yaml").resolve()
    simulation = Simulation(
        args.out / "launch.log",
        "arm:=true",
        "rosbridge:=false",
        f"seed:={args.seed}",
        f"layout:={layout_file}",
        f"world_quality:={args.quality}",
        f"people:={'false' if args.no_people else 'true'}",
    )
    rclpy.init()
    node = None
    try:
        node = Meddler(layout_lib.load(layout_file), args.seed)
        node.wall_factor = 12.0 if args.quality == "high" else 4.0  # software rendering is slow
        node.await_robot()
        wall, sim = time.monotonic(), node.now()
        steps = node.run_surprises(args.only)
        report = {
            "seed": args.seed,
            "steps": steps,
            "moves": node.moves,
            "grips": node.changes,
            "collisions": node.collisions,
            "camera": node.sensor_report(),
            "real_time_factor": round((node.now() - sim) / (time.monotonic() - wall), 2),
            "robot_said": node.said,
            "crashed_processes": simulation.crashed(),
        }
    finally:
        leave(node)
        simulation.stop()
    report["passed"] = judge.run_passed(
        [s["ok"] for s in steps],
        report["collisions"],
        report["crashed_processes"],
        [],
        report["camera"]["blind"],
    )
    (args.out / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(f"passed={report['passed']} real_time_factor={report['real_time_factor']}")
    finish(report["passed"])
