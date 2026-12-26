"""Following a person, judged against ground truth.

    ros2 run rover_benchmark follow_check --out out/follow --seed 1
    ros2 run rover_benchmark follow_check --out out/follow_lost --walk vanish

A person stands in front of the robot, is told to be followed ("follow me"), and walks to the racks,
rests, and goes round a corner into an aisle, while somebody else walks across between the two. In
the middle of the aisle the robot is told to stop. Other walks: `vanish`, the person hurries round
the corner and is gone; `vanish_stop`, the same, and the robot is told to stop while it looks for
them; `back`, the person turns round and walks up to the robot; `between`, somebody steps between
the two, stands there for a while and walks on. Ground truth is used to judge and to make people
walk, never to steer the robot. Uses world_quality:=high, because the network does not recognise
the figures of `low`.
"""

import argparse
import copy
import json
import math
import time
from functools import partial
from pathlib import Path

import rclpy
import yaml
from gz.msgs10.twist_pb2 import Twist as GzTwist
from gz.transport13 import Node as GzNode

from rover_benchmark import geometry, judge
from rover_benchmark.follow_score import FollowScore, Leader, Stage, who
from rover_benchmark.people_check import History, seconds
from rover_benchmark.scenario import Scenario, StepFailed
from rover_benchmark.sim import Simulation, leave, load_layout
from rover_gazebo import layout as layout_lib
from rover_interfaces.msg import MissionStatus, PersonArray, VoiceCommand

START = {"x": -10.0, "y": -3.6, "yaw": 0.0}
WALKS = {
    "aisle": [
        Stage(-3.6, -3.4, 0.45, rest=7.0),
        Stage(-2.5, -2.6, 0.45),
        Stage(-2.5, 2.5, 0.45),
    ],
    "vanish": [
        Stage(-5.0, -3.4, 0.45),
        Stage(-2.5, -2.8, 1.6),
        Stage(-2.5, 5.2, 1.6),
        Stage(4.0, 5.6, 1.6),
    ],
}
WALKS["vanish_stop"] = WALKS["vanish"]
WALKS["between"] = [Stage(-3.6, -3.4, 0.45, rest=16.0), *WALKS["aisle"][1:]]
WALKS["back"] = [Stage(-4.4, -3.5, 0.45), Stage(-9.5, -3.6, 0.45)]
PEOPLE = [
    # Speed 0: the people driver leaves this one to the benchmark.
    {"name": "leader", "speed": 0.0, "route": [[-7.8, -3.6], [-3.6, -3.4]]},
    # Right across and away: with a route that ends in the robot's way they pace in front of it.
    {"name": "passer_by", "speed": 0.6, "route": [[-5.3, -1.2], [-5.3, -6.4]]},
]
# `between`: the passer-by waits beside the way until the robot is near, then stands in it.
STEPS_IN = [Stage(-5.3, -3.45, 0.8, rest=8.0), Stage(-5.3, -6.4, 0.8)]
STEPS_IN_AT = -7.6  # m, x of the robot
STOP_AT = -0.5  # m, y of the leader in the aisle when the robot is told to stop


class FollowCheck(Scenario):
    def __init__(self, layout: dict, walk: str):
        self.histories = {}
        self.leader = Leader(WALKS[walk])
        self.walkers = {"leader": self.leader}
        if walk == "between":
            self.walkers["passer_by"] = Leader(STEPS_IN)
        self.score = FollowScore("leader")
        self.scoring = False
        self.tracks = None
        # Twice a second: time, robot x y yaw, leader x y, state, whom the robot tracks
        self.trace = []
        super().__init__(layout)
        self.wall_factor = 60.0  # the high world is slow without a graphics card
        self.walker = GzNode()
        self.legs = {
            name: self.walker.advertise(f"/model/{name}/cmd_vel", GzTwist) for name in self.walkers
        }
        self.create_subscription(PersonArray, "people/tracks", self.on_tracks, 20)

    def on_dynamic_poses(self, msg) -> None:
        super().on_dynamic_poses(msg)
        stamp = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        for pose in msg.pose:
            if pose.name not in self.people:
                continue
            q, p = pose.orientation, pose.position
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            self.histories.setdefault(pose.name, History()).add(stamp, p.x, p.y, yaw)
            if walker := self.walkers.get(pose.name):
                command = GzTwist()
                command.linear.x, command.angular.z = walker.command(
                    p.x, p.y, yaw, stamp, self.truth and self.truth[:2]
                )
                self.legs[pose.name].publish(command)

    def on_truth(self, msg) -> None:
        super().on_truth(msg)
        if self.scoring and "leader" in self.people:
            stamp = seconds(msg.header.stamp)
            if "passer_by" in self.walkers and self.truth[0] > STEPS_IN_AT:
                self.walkers["passer_by"].walking = True
            distance = math.dist(self.truth[:2], self.people["leader"])
            pace = math.hypot(*self.histories["leader"].velocity(stamp - 0.1))
            self.score.add_distance(stamp, distance, pace, self.speed)
            if not self.trace or stamp - self.trace[-1][0] >= 0.5:
                row = (stamp, *self.truth, *self.people["leader"])
                tracked = [
                    [p.id, self.target(self.tracks, p.id), round(p.unseen, 1)]
                    for p in self.tracks.people
                ]
                self.trace.append([*(round(v, 2) for v in row), self.status.detail, tracked])

    def on_tracks(self, msg: PersonArray) -> None:
        self.tracks = msg
        if self.scoring and self.status.state in (MissionStatus.FOLLOWING, MissionStatus.FAILED):
            self.score.add_target(self.target(msg, self.status.person))

    def target(self, msg: PersonArray, person: int) -> str:
        track = next((p for p in msg.people if p.id == person), None)
        if track is None:
            return "out of sight"
        stamp = seconds(msg.header.stamp)
        places = {name: h.at(stamp) for name, h in list(self.histories.items())}
        at = track.pose.pose.position
        world = geometry.to_world(self.layout["start"], at.x, at.y)
        name = who(world, {name: place[:2] for name, place in places.items() if place})
        # A prediction may go wrong. A track that is seen where nobody stands is a mistake.
        return "out of sight" if name == "nobody" and track.unseen > 0.0 else name

    # -- steps ----------------------------------------------------------------------------------

    def begin(self) -> dict:
        def leader_tracked():
            return self.tracks and any(
                self.target(self.tracks, p.id) == "leader" for p in self.tracks.people
            )

        if not self.spin_until(leader_tracked, 60):
            raise StepFailed("the person in front was never tracked")
        self.wait(1.0)
        said = len(self.said)
        distance = math.dist(self.truth[:2], self.people["leader"])
        self.say("follow me", VoiceCommand.FOLLOW)
        if not self.spin_until(lambda: self.heard_since(said, "following the"), 10):
            raise StepFailed("did not say whom it follows")
        self.spin_until(lambda: self.status.person > 0, 5)
        self.scoring = self.leader.walking = True
        chosen = self.target(self.tracks, self.status.person)
        words = self.said[said][1]
        return {
            "ok": chosen == "leader" and "ahead" in words,
            "chosen": chosen,
            "said": words,
            "true_distance_m": round(distance, 2),
        }

    def follow_and_stop(self, passed=judge.follow_passed) -> dict:
        arrived = self.spin_until(
            lambda: self.leader.next == 2 and self.people["leader"][1] > STOP_AT, 90
        )
        following = self.status.state == MissionStatus.FOLLOWING
        stop = self.halt("stop following")
        report = self.score.report()
        return {
            "ok": arrived and following and stop.pop("ok") and passed(report),
            "still_following_at_the_end": following,
            **report,
            **stop,
        }

    def halt(self, words: str) -> dict:
        """Tells the robot to stop, and watches that it stays where it is."""
        ended = self.say(words, VoiceCommand.STOP)
        self.scoring = False
        moving = self.moving_at_say
        stopped = self.spin_until(self.still, 10)
        halted = self.still_since if stopped else self.now()
        position = self.truth
        self.wait(5.0)  # the person walks on, a search would go on
        drift = math.dist(position[:2], self.truth[:2])
        turned = abs(math.remainder(self.truth[2] - position[2], math.tau))
        idle = self.status.state == MissionStatus.IDLE and self.status.person == 0
        return {
            "ok": judge.stop_passed(moving, stopped, halted - ended, max(drift, turned), idle),
            "moving_when_told_to_stop": moving,
            "stop_reaction_s": round(max(halted - ended, 0.0), 2),
            "drift_m": round(drift, 2),
            "drift_rad": round(turned, 2),
        }

    def stop_the_search(self) -> dict:
        said = len(self.said)
        lost = self.spin_until(lambda: self.heard_since(said, "lost sight"), 60)
        self.wait(3.0)  # into the middle of it
        self.spin_until(lambda: not self.still(), 15)
        searching = "looking" in self.status.detail
        result = self.halt("stop")
        return {**result, "ok": lost and searching and result["ok"], "searching": searching}

    def meet(self) -> dict:
        """The person comes up to the robot, which has to let them."""
        met = self.spin_until(lambda: self.leader.next == 1 and self.leader.held, 60)
        self.wait(5.0)
        self.scoring = False
        report = self.score.report()
        following = self.status.state == MissionStatus.FOLLOWING
        return {
            "ok": met and following and self.still() and judge.meeting_passed(report),
            "person_came_up": met,
            "still_following_at_the_end": following,
            "robot_stands": self.still(),
            **report,
        }

    def lose(self) -> dict:
        said = len(self.said)
        lost = self.spin_until(lambda: self.heard_since(said, "lost sight"), 60)
        at = self.truth

        def ended():
            back = self.heard_since(said, "there you are") or self.heard_since(said, "found the")
            return back or self.status.state == MissionStatus.FAILED

        self.spin_until(ended, 90)
        gave_up = self.status.state == MissionStatus.FAILED
        self.wait(3.0)
        ending = "gave up" if gave_up else "found" if ended() else ""
        self.scoring = False
        report = self.score.report()
        return {
            "ok": judge.search_passed(report, lost, ending, self.still()),
            "said_lost": lost,
            "ending": ending,
            "went_looking_m": round(math.dist(at[:2], self.truth[:2]), 1),
            **report,
        }

    def run(self, walk: str) -> list[dict]:
        steps = {
            "aisle": self.follow_and_stop,
            "between": partial(self.follow_and_stop, judge.waiting_passed),
            "vanish": self.lose,
            "vanish_stop": self.stop_the_search,
            "back": self.meet,
        }
        steps = [("follow me", self.begin), (walk, steps[walk])]
        results = []
        for name, step in steps:
            print(f"=== {name}", flush=True)
            self.clearance = (math.inf, "")
            try:
                result = step()
            except StepFailed as failure:
                result = {"ok": False, "why": str(failure)}
            result = {
                "step": name,
                **result,
                "min_clearance_m": round(self.clearance[0], 3),
                "closest_to": self.clearance[1],
                "speed_when_closest": self.speed_when_closest,
            }
            results.append(result)
            print(json.dumps(result), flush=True)
            if not result["ok"]:
                break
        self.say("stop", VoiceCommand.STOP)
        return results


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("out/follow"))
    parser.add_argument("--walk", choices=sorted(WALKS), default="aisle")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--quality", choices=("low", "high"), default="high", help="world detail")
    parser.add_argument("--arm", action="store_true", help="the robot with its arm, and the table")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    layout = copy.deepcopy(load_layout())
    layout["start"], layout["people"] = START, copy.deepcopy(PEOPLE)
    if args.walk == "between":
        layout["people"][1].update(speed=0.0, route=[[-5.3, -1.6], [-5.3, -6.4]])
    (args.out / "layout.yaml").write_text(yaml.safe_dump(layout))
    simulation = Simulation(
        args.out / "launch.log",
        f"layout:={(args.out / 'layout.yaml').resolve()}",
        f"world_quality:={args.quality}",
        f"seed:={args.seed}",
        f"arm:={str(args.arm).lower()}",
    )
    rclpy.init()
    node = None
    try:
        node = FollowCheck(layout, args.walk)
        if args.arm:
            node.boxes += layout_lib.stations(layout)
        if not node.spin_until(lambda: node.truth and node.status and node.tracks, 90):
            raise RuntimeError("no ground truth, status or tracks, see launch.log")
        node.wait(5.0)  # Nav2 lifecycle
        node.watch_sensors()
        begin, wall = node.now(), time.monotonic()
        steps = node.run(args.walk)
        elapsed = node.now() - begin
        report = {
            "walk": args.walk,
            "seed": args.seed,
            "world": args.quality,
            "arm": args.arm,
            "steps": steps,
            "collisions": node.collisions,
            "camera": node.sensor_report(),
            "driven_m": round(node.driven, 1),
            "sim_seconds": round(elapsed, 1),
            "real_time_factor": round(elapsed / (time.monotonic() - wall), 2),
            "robot_said": node.said,
            "crashed_processes": simulation.crashed(),
        }
    finally:
        if node:
            node.save_images(args.out)
            (args.out / "trace.json").write_text(json.dumps(node.trace))
        leave(node)
        simulation.stop()
    report["passed"] = judge.run_passed(
        [s["ok"] for s in steps],
        report["collisions"],
        report["crashed_processes"],
        judge.missing_people((p["name"] for p in PEOPLE), node.people),
        report["camera"]["blind"],
    )
    (args.out / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(f"passed={report['passed']} collisions={len(report['collisions'])}")
    raise SystemExit(0 if report["passed"] else 1)
