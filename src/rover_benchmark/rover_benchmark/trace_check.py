"""Does the robot reach a goal at which its map still shows somebody who has long gone?

    ros2 run rover_benchmark trace_check --out out/trace_check

Brings about on purpose what lane_check met by chance: SLAM marks a person who stands at a place,
the person leaves while the robot is too far away for the lidars to clear the map there, and no path
leads to the place any more. A post as wide as a person's legs stands for the person. It appears at
the goal, the robot looks at it and drives to the far end of the aisle, the post vanishes, and the
robot is sent to the goal. Exits 0 only if it arrives and touches nothing.
"""

import argparse
import json
import math
from pathlib import Path

import rclpy
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
from gz.transport13 import Node as GzNode

from rover_benchmark import geometry, nav_check
from rover_benchmark.nav_check import NavCheck
from rover_benchmark.sim import Simulation, finish, leave, load_layout

# World coordinates (x, y, yaw).
GOAL = (0.5, 7.0, 1.57)
LOOK = (0.5, 4.8, 1.57)  # where the robot sees the post well
FAR = (0.5, -5.8, -1.57)
RADIUS = 0.15  # m
OCCUPIED = 65  # of 100, as Nav2 reads a map


def ask(service: str, request, kind) -> None:
    ok, reply = GzNode().request(f"/world/warehouse/{service}", request, kind, Boolean, 10000)
    if not ok or not reply.data:
        raise RuntimeError(f"the simulator refused: {service}")


def put_post(x: float, y: float) -> None:
    shape = (
        f"<geometry><cylinder><radius>{RADIUS}</radius><length>1.7</length></cylinder></geometry>"
    )
    sdf = (
        f'<sdf version="1.10"><model name="post"><static>true</static>'
        f"<pose>{x} {y} 0.85 0 0 0</pose>"
        f"<link name='link'><collision name='post'>{shape}</collision>"
        f"<visual name='post'>{shape}</visual></link></model></sdf>"
    )
    ask("create", EntityFactory(sdf=sdf), EntityFactory)


def marks(node: NavCheck, x: float, y: float) -> int:
    """How many cells of the robot's map are occupied where the post stands or stood."""
    mx, my, _ = geometry.to_map(node.layout["start"], x, y, 0.0)
    info, reach = node.map.info, RADIUS + 0.1
    count = 0
    for index, value in enumerate(node.map.data):
        if value >= OCCUPIED:
            cx = info.origin.position.x + (index % info.width + 0.5) * info.resolution
            cy = info.origin.position.y + (index // info.width + 0.5) * info.resolution
            count += math.hypot(cx - mx, cy - my) < reach
    return count


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("out/trace_check"))
    parser.add_argument("--seed", type=int, default=1, help="odometry and IMU noise")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    simulation = Simulation(
        args.out / "launch.log", "speech:=false", "rosbridge:=false", f"seed:={args.seed}"
    )
    rclpy.init()
    node = None
    try:
        node = NavCheck(load_layout(), [], "trace_check")
        if not node.spin_until(lambda: node.truth and node.map, 90):
            raise RuntimeError("no ground truth or map after 90 s, see launch.log")
        put_post(*GOAL[:2])
        for place in (LOOK, FAR):
            leg = node.navigate(*place)
            print(json.dumps(leg), flush=True)
            if leg["status"] != "succeeded":
                raise RuntimeError("did not get there to prepare the check")
        ask("remove", Entity(name="post", type=Entity.MODEL), Entity)
        before = marks(node, *GOAL[:2])
        leg = node.navigate(*GOAL)
        report = {
            "seed": args.seed,
            "marks_when_sent": before,
            "marks_at_the_end": marks(node, *GOAL[:2]),
            **leg,
            "collisions": node.collisions,
            "crashed_processes": simulation.crashed(),
        }
        node.save_images(args.out)
    finally:
        leave(node)
        simulation.stop()

    if not before:
        raise RuntimeError("the map did not show the post, so nothing was checked")
    report["passed"] = (
        leg["status"] == "succeeded"
        and leg["final_error"] < nav_check.ARRIVAL_TOLERANCE
        and not report["collisions"]
        and not report["crashed_processes"]
    )
    (args.out / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report))
    finish(report["passed"])


if __name__ == "__main__":
    main()
