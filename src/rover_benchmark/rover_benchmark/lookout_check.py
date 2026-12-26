"""Count what the lookout reports as fallen while people walk, judged against ground truth.

    ros2 run rover_benchmark lookout_check --mode explore --out out/lookout_check
    ros2 run rover_benchmark lookout_check --mode patrol --carton 1
    ros2 run rover_benchmark lookout_check --replay out/lookout_check/looks.npz

Starts the simulation itself. Without --carton nothing is added to the hall, so every report is a
false one. With it a carton is put beside the way after the first round, and has to be reported
once. What the lookout looked at is kept in looks.npz, so that another rule can be tried on the same
data with --replay. Exits 0 only if nothing false was said, the carton was found and nothing was
touched.
"""

import argparse
import json
import math
import threading
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Pose
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.transport13 import Node as GzNode
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String

from rover_benchmark import geometry, judge
from rover_benchmark.nav_check import LATCHED, NavCheck
from rover_benchmark.sim import Simulation, leave, load_layout, movers
from rover_interfaces.action import Explore
from rover_interfaces.msg import FallenThingArray, MissionStatus, VoiceCommand
from rover_interfaces.srv import SavePlace
from rover_lookout import core
from rover_lookout.node import Lookout

# The patrol: places in the world (x, y, yaw), on or beside the ways people walk.
POSTS = {
    "warehouse": {
        "north gate": (-3.3, 5.5, 0.0),
        "east gate": (8.5, 1.0, -math.pi / 2),
        "south gate": (-2.0, -5.3, 0.0),
        "charging gate": (-10.2, -4.5, math.pi),
    },
    "warehouse_large": {
        "west gate": (-6.0, -1.5, 0.0),
        "charging gate": (-8.4, -9.6, -math.pi / 2),
        "south gate": (-1.4, -11.5, 0.0),
        "east gate": (6.0, 0.2, math.pi),
        "north gate": (-4.6, 9.9, -math.pi / 2),
    },
}
# Where a carton is put (x, y, yaw), beside the way of the patrol.
CARTONS = {
    "warehouse": [(3.0, -4.1, 0.3), (-8.0, 1.0, 0.3)],
    "warehouse_large": [(-5.4, -4.3, 0.3), (0.9, 6.0, 0.3)],
}
CARTON_AFAR = 4.0  # m from the robot, so that it does not see it come
CARTON_SIZE = (0.35, 0.3, 0.18)
IS_CARTON = 0.6  # m between a report and the middle of the carton
LOOK_BACK = 10.0  # s: who has been near a false report shortly before


class Recorder(Lookout):
    """The lookout's own way from topics to points, but it only keeps them."""

    def __init__(self, truth):
        super().__init__()
        self._truth = truth  # returns the movers' true positions on the map
        self._floor = self
        self.looks = []
        self.stamp = 0.0

    def _on_people(self, msg) -> None:
        self.stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        super()._on_people(msg)

    def look(self, points, camera, people=None, *_) -> list:
        points = points[(np.abs(points) < 32).all(axis=1)]
        self.looks.append(
            {
                "stamp": self.stamp,
                "points": np.round(points * 1000).astype(np.int16),  # mm
                "camera": camera,
                "people": np.zeros((0, 2)) if people is None else people[:, :2],
                "truth": np.array(self._truth()).reshape(-1, 2),
            }
        )
        return []

    def save(self, path: Path) -> None:
        columns = {}
        for name in ("points", "people", "truth"):
            columns[name] = np.concatenate([look[name] for look in self.looks])
            columns[f"{name}_count"] = np.array([len(look[name]) for look in self.looks])
        for name in ("stamp", "camera"):
            columns[name] = np.array([look[name] for look in self.looks])
        np.savez_compressed(path, **columns)


def load(path: Path) -> list[dict]:
    data = dict(np.load(path))
    looks = [
        {"stamp": float(stamp), "camera": camera}
        for stamp, camera in zip(data["stamp"], data["camera"], strict=True)
    ]
    for name in ("points", "people", "truth"):
        parts = np.split(data[name], np.cumsum(data[f"{name}_count"])[:-1])
        for look, part in zip(looks, parts, strict=True):
            look[name] = part
    return looks


def replay(looks: list[dict]) -> list[tuple[float, tuple[float, float]]]:
    """(time, position) of everything the rule in core.py would have reported."""
    floor, reports = core.Floor(), []
    for look in looks:
        points = look["points"] / 1000.0
        people = look["people"] if len(look["people"]) else None
        for found in floor.look(points, look["camera"], people):
            reports.append((look["stamp"], found.position))
    return reports


def judged(reports, looks: list[dict], carton=None) -> list[dict]:
    """Every report with what it was: the carton, or how near somebody had been just before."""
    result = []
    for stamp, at in reports:
        near = [
            float(np.hypot(*(look["truth"] - at).T).min())
            for look in looks
            if stamp - LOOK_BACK <= look["stamp"] <= stamp and len(look["truth"])
        ]
        result.append(
            {
                "t": round(stamp, 1),
                "at": [round(v, 2) for v in at],
                "carton": carton is not None and math.dist(at, carton) < IS_CARTON,
                "somebody_within_m": round(min(near), 2) if near else None,
            }
        )
    return result


class LookoutCheck(NavCheck):
    def __init__(self, layout: dict):
        super().__init__(layout, [], "lookout_check")
        self.reports = []  # (time, position on the map)
        self.status = MissionStatus()
        self.arrivals = 0
        self.create_subscription(FallenThingArray, "lookout/report", self.on_report, LATCHED)
        self.create_subscription(MissionStatus, "mission/status", self.on_status, LATCHED)
        self.create_subscription(String, "voice/say", self.on_say, 50)
        self.orders = self.create_publisher(VoiceCommand, "voice/command", 10)
        self.saving = self.create_client(SavePlace, "places/save")
        self.explore = ActionClient(self, Explore, "explore")

    def on_report(self, msg: FallenThingArray) -> None:
        for thing in msg.things:
            at = (thing.pose.position.x, thing.pose.position.y)
            entry = (thing.header.stamp.sec + thing.header.stamp.nanosec * 1e-9, at)
            if entry not in self.reports:
                self.reports.append(entry)

    def on_status(self, msg: MissionStatus) -> None:
        self.status = msg

    def on_say(self, msg: String) -> None:
        self.arrivals += "arrived at" in msg.data.lower()

    def on_map(self, x: float, y: float, yaw: float = 0.0) -> tuple:
        return geometry.to_map(self.layout["start"], x, y, yaw)

    def movers_on_map(self) -> list[tuple[float, float]]:
        where = [*self.people.values(), *((box.x, box.y) for box in self.vehicles.values())]
        return [self.on_map(*at)[:2] for at in where]

    def begin_exploring(self) -> None:
        sending = self.explore.send_goal_async(Explore.Goal())
        self.spin_until(sending.done, 20)
        if not sending.done() or not sending.result().accepted:
            raise RuntimeError("the explorer refused, see launch.log")

    def begin_patrol(self, posts: dict) -> None:
        for name, pose in posts.items():
            x, y, yaw = self.on_map(*pose)
            request = SavePlace.Request(name=name, pose=Pose())
            request.pose.position.x, request.pose.position.y = x, y
            request.pose.orientation.z, request.pose.orientation.w = (
                math.sin(yaw / 2),
                math.cos(yaw / 2),
            )
            answer = self.saving.call_async(request)
            self.spin_until(answer.done, 10)
        self.spin_until(lambda: False, 1.0)
        # As the intent node would send it; without speech there is none.
        names = list(posts)
        order = VoiceCommand(
            action=VoiceCommand.PATROL, place=names[0], stops=names, confidence=1.0
        )
        self.orders.publish(order)
        if not self.spin_until(lambda: self.status.state == MissionStatus.NAVIGATING, 20):
            raise RuntimeError(f"the patrol did not begin: {self.status}")

    def put_carton(self, x: float, y: float, yaw: float) -> None:
        size = " ".join(str(v) for v in CARTON_SIZE)
        shape = f"<geometry><box><size>{size}</size></box></geometry>"
        colour = "<material><diffuse>0.6 0.45 0.3 1</diffuse></material>"
        request = EntityFactory(
            sdf=f'<sdf version="1.10"><model name="fallen_carton"><static>true</static>'
            f"<pose>{x} {y} {CARTON_SIZE[2] / 2} 0 0 {yaw}</pose><link name='link'>"
            f"<collision name='box'>{shape}</collision>"
            f"<visual name='box'>{shape}{colour}</visual></link></model></sdf>"
        )
        done, reply = GzNode().request(
            "/world/warehouse/create", request, EntityFactory, Boolean, 10000
        )
        if not done or not reply.data:
            raise RuntimeError("the simulator did not take the carton")


def run(node: LookoutCheck, args: argparse.Namespace) -> dict:
    if not node.spin_until(lambda: node.truth and node.map, 120):
        raise RuntimeError("no ground truth or map after 120 s, see launch.log")
    if not node.client.wait_for_server(timeout_sec=60):
        raise RuntimeError("Nav2 did not come up, see launch.log")
    node.spin_until(lambda: False, 8.0)  # Nav2 lifecycle
    node.watch_sensors()
    started, put, errors = node.now(), None, []
    posts = POSTS[args.layout]
    carton = CARTONS[args.layout][args.carton - 1] if args.carton else None
    node.begin_exploring() if args.mode == "explore" else node.begin_patrol(posts)

    def over() -> bool:
        nonlocal put
        if (
            carton
            and put is None
            and node.arrivals > len(posts)
            and math.dist(node.truth[:2], carton[:2]) > CARTON_AFAR
        ):
            node.put_carton(*carton)
            put = node.now()
        if not errors or node.now() - errors[-1][0] > 1.0:
            errors.append((node.now(), node.localisation_error() or 0.0))
        return node.now() - started >= args.seconds

    node.spin_until(over, args.seconds * 8)
    return {
        "mode": args.mode,
        "layout": args.layout,
        "seconds": round(node.now() - started, 1),
        "driven": round(node.driven, 1),
        "arrivals": node.arrivals,
        "carton": carton and [round(v, 2) for v in node.on_map(*carton)[:2]],
        "carton_put_after": put and round(put - started, 1),
        "localisation_error_max": round(max(error for _, error in errors), 3),
        "collisions": node.collisions,
        "camera": node.sensor_report(),
        "people_not_observed": judge.missing_people(movers(node.layout), node.observed()),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", type=Path, default=Path("out/lookout_check"))
    parser.add_argument("--mode", choices=("explore", "patrol"), default="patrol")
    parser.add_argument("--layout", choices=POSTS, default="warehouse")
    parser.add_argument("--seconds", type=float, default=600.0, help="simulated")
    parser.add_argument("--seed", type=int, default=1, help="odometry and IMU noise")
    parser.add_argument(
        "--carton", type=int, default=0, choices=(1, 2), help="put one down at this spot"
    )
    parser.add_argument(
        "--kidnap-watch", action="store_true", help="with the watch that holds reports back"
    )
    parser.add_argument("--replay", type=Path, help="only judge the rule on these looks")
    args = parser.parse_args()
    if args.carton and args.mode == "explore":
        parser.error("--carton needs a patrol, which passes a place more than once")
    if args.replay:
        looks = load(args.replay)
        print(json.dumps(judged(replay(looks), looks), indent=1))
        return
    args.out.mkdir(parents=True, exist_ok=True)

    simulation = Simulation(
        args.out / "launch.log",
        f"layout:={args.layout}",
        f"seed:={args.seed}",
        "speech:=false",
        "rosbridge:=false",
        f"kidnap_watch:={str(args.kidnap_watch).lower()}",
    )
    rclpy.init()
    node = recorder = None
    try:
        node = LookoutCheck(load_layout(args.layout))
        recorder = Recorder(node.movers_on_map)
        executor = SingleThreadedExecutor()
        executor.add_node(recorder)
        spinning = threading.Thread(target=executor.spin, daemon=True)
        spinning.start()
        report = run(node, args)
        report["crashed_processes"] = simulation.crashed()
        executor.shutdown()
        spinning.join(timeout=10)
        recorder.save(args.out / "looks.npz")
        report["reports"] = judged(node.reports, recorder.looks, report["carton"])
    finally:
        if recorder:
            recorder.destroy_node()
        leave(node)
        simulation.stop()

    report["false_reports"] = sum(not entry["carton"] for entry in report["reports"])
    found = sum(entry["carton"] for entry in report["reports"])
    report["passed"] = judge.run_passed(
        [report["false_reports"] == 0, found == bool(args.carton)],
        report["collisions"],
        report["crashed_processes"],
        report["people_not_observed"],
        report["camera"]["blind"],
    )
    (args.out / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report))
    raise SystemExit(0 if report["passed"] else 1)


if __name__ == "__main__":
    main()
