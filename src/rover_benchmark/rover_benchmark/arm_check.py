"""The arm, judged against ground truth: bring boxes from the table to places, and stop half way.

    ros2 run rover_benchmark arm_check --out out/arm_check

Starts the simulation itself, with no map, and talks to the robot through /voice/text_in.
Where the boxes really are comes from the simulator and is used to judge only.
"""

import argparse
import json
import math
import time
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_pb2 import Pose
from gz.transport13 import Node as GzNode
from sensor_msgs.msg import JointState

from rover_benchmark import judge, spots
from rover_benchmark.scenario import Scenario, StepFailed
from rover_benchmark.sim import Simulation, finish, leave
from rover_gazebo import layout as layout_lib
from rover_interfaces.msg import MissionStatus, VoiceCommand

HANDLING = MissionStatus.HANDLING
LIFTED = 0.05  # m above where it stood: the box is in the air
STILL_JOINT = 0.02  # rad/s
DELIVERIES = [("red box", "area b"), ("blue box", "area b"), ("green box", "charging station")]


class ArmCheck(Scenario):
    def __init__(self, layout: dict):
        self.items = {}
        self.turns = {}  # yaw, radians
        self.brought = {}  # so many boxes stand before each sign
        self.tilts = {}  # degrees, the largest since largest_tilts(): a box can stand up again
        self.names = {i["name"].replace(" ", "_"): i["name"] for i in layout["items"]}
        self.heights = {i["name"]: layout_lib.item_size(i)[2] for i in layout["items"]}
        self.gz = GzNode()
        super().__init__(layout)
        self.boxes += layout_lib.stations(layout)
        self.arm_speed = 0.0
        self.arm_joints = ()
        self.create_subscription(JointState, "joint_states", self.on_joints, 20)

    def await_robot(self) -> None:
        ready = self.spin_until(
            lambda: self.truth and self.map and self.status and self.items and self.arm_joints, 150
        )
        if not ready or not self.spin_until(lambda: self.text_in.get_subscription_count() > 0, 60):
            raise RuntimeError("the robot did not come up, see launch.log")
        self.wait(8.0)
        self.watch_sensors()

    def on_dynamic_poses(self, msg):
        super().on_dynamic_poses(msg)
        for p in msg.pose:
            if p.name in self.names:
                q = p.orientation
                up = 1 - 2 * (q.x * q.x + q.y * q.y)  # 1 when upright
                name = self.names[p.name]
                height = p.position.z - self.heights[name] / 2
                self.turns[name] = math.atan2(
                    2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)
                )
                self.items[name] = (p.position.x, p.position.y, height, up)
                tilt = math.degrees(math.acos(max(-1.0, min(1.0, up))))
                self.tilts[name] = max(self.tilts.get(name, 0.0), tilt)

    def move_item(self, name: str, x: float, y: float, z: float, yaw: float) -> None:
        """Puts a box somewhere else, with the simulator's pose service."""
        pose = Pose(name=name.replace(" ", "_"))
        pose.position.x, pose.position.y = x, y
        pose.position.z = z + self.heights[name] / 2 + 0.002
        pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        ok, reply = self.gz.request("/world/warehouse/set_pose", pose, Pose, Boolean, 2000)
        if not (ok and reply.data):
            raise RuntimeError(f"the simulator did not move the {name}")

    def largest_tilts(self) -> dict[str, float]:
        """Of every box since the last call, on the table, in the grip and on the floor."""
        tilts, self.tilts = self.tilts, {}
        return {name: round(tilt, 1) for name, tilt in tilts.items()}

    def on_joints(self, msg: JointState):
        pairs = [(p, v) for n, p, v in zip(msg.name, msg.position, msg.velocity, strict=True)
                 if n.startswith("arm_")]  # fmt: skip
        if pairs:
            self.arm_joints = tuple(p for p, _ in pairs)
            self.arm_speed = max(abs(v) for _, v in pairs)

    def off_target(self, item: str, place: str) -> tuple[float, float]:
        """How far a box stands from where it should, in metres and degrees: in the middle of the
        square before the sign, and parallel to it. The charging station
        has no square, there it is 0.22 m from the sign."""
        sign = next(s for s in self.layout["signs"] if s["name"] == place)
        spots = layout_lib.before(sign, 0.22 if place == "charging station" else 0.55)
        away = min(math.dist(self.items[item][:2], spot) for spot in spots)
        turned = math.remainder(self.turns[item] - sign["pose"][2], math.pi / 2)
        return round(away, 3), round(abs(math.degrees(turned)), 1)

    def near_enough(self, item: str, place: str) -> dict:
        off, turned = self.off_target(item, place)
        return {"ok": off <= judge.PLACED_WITHIN, "off_target_m": off, "turned_deg": turned}

    def well_placed(self, item: str, place: str) -> dict:
        """On a square every box has its own slot. The second one is 0.40 m from the middle."""
        sign = next(s for s in self.layout["signs"] if s["name"] == place)
        result = self.near_enough(item, place)
        if not spots.has_square(sign):
            return result
        number = self.brought.get(place, 0)
        self.brought[place] = number + 1
        away = 1000 * spots.from_slot(sign, number, *self.items[item][:2])
        ok = away <= judge.MAX_FROM_SLOT and result["turned_deg"] <= judge.MAX_TURNED
        return result | {"ok": ok, "from_slot_mm": round(away, 1)}

    def deliver(self, item: str, place: str, called: str = "", on: float = 0.0) -> dict:
        """`called`: how the robot knows the box if several are alike. `on`: m, how high it goes."""
        called = called or item
        since, said = len(self.statuses), len(self.said)
        start = self.items[item]
        self.say(f"bring the {called} to {place}", VoiceCommand.DELIVER, place)
        times = {}

        def phase(name, condition, timeout):
            began = self.now()
            if not self.spin_until(lambda: condition() or self.failed(since), timeout):
                raise StepFailed(f"{name}: nothing for {timeout:.0f} s")
            if self.failed(since):
                raise StepFailed(f"{name}: {self.said[-1][1]}")
            times[name] = round(self.now() - began, 1)

        phase("to_table_s", lambda: self.status.state == HANDLING, self.search_timeout)
        phase("pick_s", lambda: self.items[item][2] > start[2] + LIFTED, 180)
        times["lifted_after_s"] = round(sum(times.values()), 1)
        # Until the robot may drive off again, counted like pick_s from reaching the table.
        phase("folded_s", lambda: self.status.state != HANDLING, 60)
        times["ready_s"] = round(times["pick_s"] + times.pop("folded_s"), 1)
        lowest = [math.inf]

        def carried():
            lowest[0] = min(lowest[0], self.items[item][2])
            return self.status.state == HANDLING and self.status.detail.startswith("putting")

        phase("carry_s", carried, self.search_timeout)
        phase("place_s", lambda: self.status.state == MissionStatus.SUCCEEDED, 180)
        self.wait(2.0)
        x, y, height, up = self.items[item]
        print(
            f"{item} stands at {x:.2f} {y:.2f}, {height:.3f} m up, upright {up:.3f}, "
            f"robot {self.truth}",
            flush=True,
        )
        height -= on
        placed = self.well_placed(item, place)
        return {
            **placed,
            "ok": lowest[0] > 0.2 and abs(height) < 0.01 and up > 0.99
            and placed["ok"]
            and self.heard_since(said, f"the {called} is at"),
            "lifted": True,
            "lowest_while_carried_m": round(lowest[0], 3),
            "standing_upright": up > 0.99 and abs(height) < 0.01,
            **times,
        }  # fmt: skip

    def failed(self, since: int) -> bool:
        return any(state == MissionStatus.FAILED for _, state, _ in self.statuses[since:])

    def stop_while_reaching(self, item: str) -> dict:
        """ "Stop" while the arm is moving: everything freezes. Then it folds up and drives on."""
        self.say(f"pick up the {item}", VoiceCommand.DELIVER)
        if not self.spin_until(lambda: self.status.state == HANDLING, self.search_timeout):
            raise StepFailed("never got to the table")
        if not self.spin_until(lambda: self.arm_speed > 0.2, 120):
            raise StepFailed("the arm never moved")
        ended = self.say("stop", VoiceCommand.STOP)
        moving = self.arm_speed > 0.05
        stopped = self.spin_until(lambda: self.arm_speed < STILL_JOINT and self.still(), 10)
        reaction = self.now() - ended
        frozen = self.arm_joints
        self.wait(4.0)
        drift = max(abs(a - b) for a, b in zip(frozen, self.arm_joints, strict=True))
        idle = self.status.state == MissionStatus.IDLE
        since = len(self.statuses)
        self.say("go back home", VoiceCommand.RETURN_HOME)
        self.await_arrival("home", since)
        return {
            "ok": moving and stopped and idle and drift < 0.01
            and reaction <= judge.MAX_STOP_REACTION
            and self.home_error() < 0.8,
            "arm_moving_when_said": moving,
            "arm_still_after_s": round(reaction, 2),
            "arm_drift_rad": round(drift, 4),
            "home_error_m": round(self.home_error(), 2),
        }  # fmt: skip

    def run(self, deliveries: list, stop: bool) -> list[dict]:
        steps = [
            (f"bring the {item} to {place}", lambda i=item, p=place: self.deliver(i, p))
            for item, place in deliveries
        ]
        if stop:
            left = next(i for i in self.names.values() if i not in dict(deliveries))
            steps.append(("stop while reaching", lambda: self.stop_while_reaching(left)))
        results = []
        for name, step in steps:
            print(f"=== {name}", flush=True)
            self.largest_tilts()
            started = self.now()
            try:
                result = step()
            except StepFailed as failure:
                result = {"ok": False, "why": str(failure)}
                self.send_text("stop")
                self.wait(3.0)
            tilts = result["largest_tilt_deg"] = self.largest_tilts()
            result["ok"] = result["ok"] and max(tilts.values(), default=0.0) <= judge.MAX_TILT
            results.append({"step": name, **result, "seconds": round(self.now() - started, 1)})
            print(json.dumps(results[-1]), flush=True)
        return results


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("out/arm_check"))
    parser.add_argument("--deliveries", type=int, default=2, choices=range(len(DELIVERIES) + 1))
    parser.add_argument("--item", choices=[i for i, _ in DELIVERIES], help="only this box")
    parser.add_argument(
        "--start", type=float, nargs=3, metavar=("X", "Y", "YAW"),
        help="where the robot starts; -3.2 -6.55 -1.5708 is 1 m in front of the table",
    )  # fmt: skip
    parser.add_argument("--place", help="where to bring all boxes, such as 'area c'")
    parser.add_argument("--no-stop", action="store_true", help="leave out the stop test")
    parser.add_argument("--no-people", action="store_true")
    parser.add_argument("--quality", choices=("low", "high"), default="low")
    parser.add_argument("--seed", type=int, default=1, help="odometry and IMU noise")
    parser.add_argument("--layout", default="warehouse", help="a hall such as warehouse_large, or "
                        "a layout file, such as one that starts beside the table")  # fmt: skip
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    share = Path(get_package_share_directory("rover_gazebo"))
    layout_file = layout_lib.find(args.layout, share).resolve()
    layout = layout_lib.load(layout_file)
    if args.start:
        layout["start"] = dict(zip(("x", "y", "yaw"), args.start, strict=True))
        layout_file = (args.out / "layout.yaml").resolve()
        layout_file.write_text(yaml.safe_dump(layout))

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
        node = ArmCheck(layout)
        if args.quality == "high":  # 0.08 of real time without a graphics card
            node.wall_factor = 30.0
        node.await_robot()
        wall, sim = time.monotonic(), node.now()
        chosen = [d for d in DELIVERIES if d[0] == args.item] or DELIVERIES[: args.deliveries]
        deliveries = [(i, args.place or p) for i, p in chosen]
        steps = node.run(deliveries, not args.no_stop)
        report = {
            "seed": args.seed,
            "steps": steps,
            "collisions": node.collisions,
            "camera": node.sensor_report(),
            "real_time_factor": round((node.now() - sim) / (time.monotonic() - wall), 2),
            "driven_m": round(node.driven, 1),
            "robot_said": node.said,
            "crashed_processes": simulation.crashed(),
        }
        node.save_images(args.out)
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
