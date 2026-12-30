"""Does the robot give way to somebody who stands on its goal?

    ros2 run rover_benchmark goal_check --out out/goal_check
    ros2 run rover_benchmark goal_check --stays --out out/goal_check_stays
    ros2 run rover_benchmark goal_check --behind --out out/goal_check_behind

Brings about on purpose what lane_check met by chance: a person stands on the goal and wants to
walk on, past the robot, but not while it is right in front of them. A robot that waits there for
the goal to become free waits for ever. The person stands until the robot has stopped near them, as
somebody would who wants to see what it does, and then walks on as in every other check: whenever
the robot is not within 0.9 m ahead of them. Exits 0 only if the robot has stopped so far off that
they can do so, arrives and touches nothing. One that stops nearer gets there as well now and then:
when a recovery happens to move it out of the way.

With --stays the person never leaves. Then the robot has to give up, but not at once, and to keep
its distance until then.

With --behind the robot has driven past the goal. It stands where the person wants to go, in front
of a forklift that leaves it no room to step away.
"""

import argparse
import json
import math
from pathlib import Path

import rclpy
import yaml
from gz.msgs10.twist_pb2 import Twist as GzTwist
from gz.transport13 import Node as GzNode

from rover_benchmark import nav_check
from rover_benchmark.people_watch import PeopleWatch
from rover_benchmark.sim import Simulation, finish, heading, leave, load_layout
from rover_gazebo.people_driver import COURTESY_DISTANCE, Walker

# World coordinates (x, y, yaw), the aisle of lane_check and its goal.
START = (-1.0, 5.6, 0.0)
GOAL = (6.3, 5.6, 0.0)
ROUTE = [GOAL[:2], (-5.5, 5.6)]
# With --behind, as it came about in lane_check: the forklift stands north of BEHIND,
# and the robot faces it, with the person at its back.
BEHIND = (7.25, 6.0, 1.1)
ROUTE_BEHIND = [(6.5, 5.6), (7.0, 5.6), (-5.5, 5.6)]
PACE = 0.7  # m/s
NEAR = 4.0  # m: a robot that stops farther off has not come to the person
LOOKS = 2.0  # s the robot stands before the person walks on
PATIENCE = 30.0  # s the robot has to wait before it gives up, with --stays
APART = 0.5  # m it has to leave to the person while it waits


class GoalCheck(PeopleWatch):
    def __init__(self, layout: dict, route: list | None):
        super().__init__(layout, "goal_check")
        self.walker = Walker(route, PACE) if route else None
        self.off = False  # on the way to the goal
        self.walks_since = None
        self.waited_at = None  # m from the person, when they walked on
        self.legs = GzNode().advertise("/model/person_1/cmd_vel", GzTwist)

    def on_dynamic_poses(self, msg):
        super().on_dynamic_poses(msg)
        for pose in msg.pose:
            if pose.name != "person_1" or not self.truth or not self.walker or not self.off:
                continue
            x, y = pose.position.x, pose.position.y
            apart = math.dist(self.truth[:2], (x, y))
            stood = self.still_since is not None and self.now() - self.still_since > LOOKS
            if self.walks_since is None and stood and apart < NEAR:
                self.walks_since, self.waited_at = self.stamp(), round(apart, 2)
            if self.walks_since is not None:
                command = GzTwist()
                command.linear.x, command.angular.z = self.walker.command(
                    x, y, heading(pose.orientation), self.truth[:2]
                )
                self.legs.publish(command)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("out/goal_check"))
    parser.add_argument("--seed", type=int, default=1, help="odometry and IMU noise")
    parser.add_argument("--stays", action="store_true", help="the person never walks on")
    parser.add_argument("--behind", action="store_true", help="the robot stands past the goal")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    start, route = (BEHIND, ROUTE_BEHIND) if args.behind else (START, ROUTE)
    layout = load_layout()
    # Speed 0: the people driver leaves this one to the benchmark.
    layout["people"] = [{"name": "person_1", "speed": 0.0, "route": [list(p) for p in route]}]
    (args.out / "layout.yaml").write_text(yaml.safe_dump(layout))
    simulation = Simulation(
        args.out / "launch.log",
        "speech:=false",
        "rosbridge:=false",
        f"seed:={args.seed}",
        f"layout:={(args.out / 'layout.yaml').resolve()}",
    )
    rclpy.init()
    node = None
    try:
        node = GoalCheck(layout, None if args.stays else route)
        if not node.spin_until(lambda: node.truth and node.map, 90):
            raise RuntimeError("no ground truth or map after 90 s, see launch.log")
        if node.navigate(*start)["status"] != "succeeded":
            raise RuntimeError("did not get to the start")
        node.begin()
        node.off = True
        leg = node.navigate(*GOAL)
        report = {
            "seed": args.seed,
            "stays": args.stays,
            "behind": args.behind,
            **leg,
            "ended_at": [round(v, 2) for v in node.truth],
            "person_at": [round(v, 2) for v in node.people["person_1"]],
            "person_walked_on_at": node.walks_since,
            "robot_was_then_m_away": node.waited_at,
            **node.summary(),
            "crashed_processes": simulation.crashed(),
        }
        node.save_images(args.out)
    finally:
        leave(node)
        simulation.stop()

    if args.stays:
        right = (
            leg["status"] == "failed" and leg["seconds"] > PATIENCE and leg["min_clearance"] > APART
        )
    else:
        right = (
            leg["status"] == "succeeded"
            and leg["final_error"] < nav_check.ARRIVAL_TOLERANCE
            # From behind the goal it begins too near on purpose.
            and (args.behind or (report["robot_was_then_m_away"] or 0.0) > COURTESY_DISTANCE)
        )
    report["passed"] = right and not report["collisions"] and not report["crashed_processes"]
    (args.out / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report))
    finish(report["passed"])


if __name__ == "__main__":
    main()
