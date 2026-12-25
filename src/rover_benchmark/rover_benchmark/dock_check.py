"""Send the robot to its charger from several places and judge every docking by ground truth.

    ros2 run rover_benchmark dock_check --out out/dock_check

Starts the simulation itself with an unknown building. The first docking starts where the robot is
switched on and includes finding the station; for the others the robot has to leave the charger and
drive away first. At the end it is stopped in the middle of the last metre. --docks N does only the
first N. With --low-battery nobody asks for charging: the robot explores with a battery just above
its limit and has to go by itself. Exits 0 only if everything succeeds without touching anything.
"""

import argparse
import json
import math
import time
from pathlib import Path

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String

from rover_benchmark import geometry, judge
from rover_benchmark.sim import Simulation, Watcher, load_layout
from rover_interfaces.msg import MissionStatus, VoiceCommand
from rover_interfaces.srv import SavePlace

# Where the dockings after the first start from, in world coordinates (x, y, yaw).
STARTS = [(-2.0, -5.3, 0.0), (-9.0, 0.5, 1.57)]
SEARCH_TIMEOUT = 600.0  # simulated seconds, exploring included
DRIVE_TIMEOUT = 180.0
STOP_TIMEOUT = 2.0
POSITION_TOLERANCE = 0.08  # m from the middle of the charging plate
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class DockCheck(Watcher):
    def __init__(self, layout: dict):
        super().__init__("dock_check", layout)
        self.status = None
        self.battery = None
        self.said = []
        self.command = self.create_publisher(VoiceCommand, "voice/command", 10)
        self.save = self.create_client(SavePlace, "places/save")
        self.create_subscription(
            MissionStatus, "mission/status", lambda m: setattr(self, "status", m), LATCHED
        )
        self.create_subscription(
            BatteryState, "battery_state", lambda m: setattr(self, "battery", m), 10
        )
        self.create_subscription(String, "voice/say", self.on_say, 50)

    def on_say(self, msg: String):
        self.said.append(msg.data)
        print(f"[{self.stamp():7.1f}] robot: {msg.data}", flush=True)

    def wait_for(self, condition, sim_timeout: float) -> bool:
        start, wall_deadline = self.now(), time.monotonic() + max(sim_timeout * 3, 10.0)
        while not condition():
            if self.now() - start > sim_timeout or time.monotonic() > wall_deadline:
                return False
            rclpy.spin_once(self, timeout_sec=0.05)
        return True

    def order(self, action: int, place: str = ""):
        print(f"[{self.stamp():7.1f}] order: {action} {place}", flush=True)
        self.command.publish(VoiceCommand(action=action, place=place, confidence=1.0))

    def reaches(self, state: int, timeout: float) -> bool:
        """Whether the mission gets into a state before it fails or the time is up."""
        ends = (state, MissionStatus.FAILED)
        self.wait_for(lambda: self.status.state not in ends, 5.0)  # the order takes a moment
        self.wait_for(lambda: self.status.state in ends, timeout)
        return self.status.state == state

    def charging(self) -> bool:
        return bool(self.battery) and self.battery.current > 0

    def plate(self):
        """The nearest charging plate."""
        plates = [charger["pose"] for charger in self.layout["chargers"]]
        return min(plates, key=lambda p: math.dist(p[:2], self.truth[:2]))

    def dock(self, timeout: float) -> dict:
        self.clearance = (math.inf, "")
        begin, start, driven = self.now(), self.truth, self.driven
        docked = self.reaches(MissionStatus.CHARGING, timeout)
        seconds = self.now() - begin
        self.wait_for(self.still, 5.0)
        self.wait_for(lambda: False, 2.0)
        x, y, yaw = self.plate()
        ahead, left = self.truth[0] - x, self.truth[1] - y
        error = math.hypot(ahead, left)
        return {
            "from": [round(v, 2) for v in start],
            "docked": docked,
            "charging": self.charging(),
            "seconds": round(seconds, 1),
            "distance_driven": round(self.driven - driven, 2),
            "position_error": round(error, 3),
            "along": round(ahead * math.cos(yaw) + left * math.sin(yaw), 3),
            "across": round(left * math.cos(yaw) - ahead * math.sin(yaw), 3),
            "heading_error_deg": round(
                math.degrees(math.remainder(self.truth[2] - yaw, math.tau)), 1
            ),
            "min_clearance": round(self.clearance[0], 3),
            "closest_to": self.clearance[1],
            "passed": docked and self.charging() and error <= POSITION_TOLERANCE,
        }

    def drive_to(self, name: str, x: float, y: float, yaw: float) -> bool:
        """Saves the place in the robot's registry and sends it there like any other."""
        x, y, yaw = geometry.to_map(self.layout["start"], x, y, yaw)
        request = SavePlace.Request(name=name, use_current_pose=False)
        request.pose.position.x, request.pose.position.y = x, y
        request.pose.orientation.z, request.pose.orientation.w = (
            math.sin(yaw / 2),
            math.cos(yaw / 2),
        )
        saving = self.save.call_async(request)
        self.wait_for(saving.done, 10.0)
        self.wait_for(lambda: False, 1.0)  # until /places has it
        self.order(VoiceCommand.GO_TO, name)
        return self.reaches(MissionStatus.SUCCEEDED, DRIVE_TIMEOUT)

    def stop_on_the_way_in(self) -> dict:
        self.order(VoiceCommand.CHARGE)
        close = self.wait_for(
            lambda: (
                self.status.state == MissionStatus.DOCKING
                and math.dist(self.truth[:2], self.plate()[:2]) < 0.6
                and not self.still()
            ),
            DRIVE_TIMEOUT,
        )
        self.order(VoiceCommand.STOP)
        begin = self.now()
        stopped = self.wait_for(self.still, STOP_TIMEOUT)
        seconds, where = self.now() - begin, self.truth
        self.wait_for(lambda: False, 5.0)
        moved = math.dist(where[:2], self.truth[:2])
        idle = self.status.state == MissionStatus.IDLE
        return {
            "to_plate": round(math.dist(where[:2], self.plate()[:2]), 2),
            "seconds_to_stop": round(seconds, 2),
            "moved_afterwards": round(moved, 3),
            "passed": close and stopped and idle and moved < 0.05,
        }


def ready(node: DockCheck):
    up = node.wait_for(
        lambda: node.truth and node.status and node.battery and node.save.service_is_ready(), 90
    )
    if not up:
        raise RuntimeError("no ground truth, mission or battery after 90 s, see launch.log")
    # Nav2's lifecycle nodes activate one after the other, the docking server last.
    if not node.wait_for(lambda: node.count_publishers("cmd_vel_nav") >= 4, 90):
        raise RuntimeError("Nav2 did not come up, see launch.log")
    node.wait_for(lambda: False, 10.0)


def on_command(node: DockCheck, docks: int) -> dict:
    node.order(VoiceCommand.CHARGE)
    results = [node.dock(SEARCH_TIMEOUT)]
    print(json.dumps(results[-1]), flush=True)
    for i, start in enumerate(STARTS[: docks - 1], start=2):
        if not node.drive_to(f"start {i}", *start):
            results.append({"from": list(start), "docked": False, "passed": False})
            continue
        node.order(VoiceCommand.CHARGE)
        results.append(node.dock(DRIVE_TIMEOUT))
        print(json.dumps(results[-1]), flush=True)
    away = node.drive_to("start 2", *STARTS[0])
    stop = node.stop_on_the_way_in() if away else {"passed": False}
    print(json.dumps(stop), flush=True)
    return {"docks": results, "stop": stop}


def by_itself(node: DockCheck) -> dict:
    node.order(VoiceCommand.EXPLORE)
    result = node.dock(SEARCH_TIMEOUT)
    result["battery"] = round(node.battery.percentage, 3)
    print(json.dumps(result), flush=True)
    return {"docks": [result], "stop": None}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("out/dock_check"))
    parser.add_argument("--docks", type=int, choices=(1, 2, 3), default=3)
    parser.add_argument("--low-battery", action="store_true")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    simulation = Simulation(
        args.out / "launch.log",
        "speech:=false",
        "rosbridge:=false",
        f"battery_level:={0.205 if args.low_battery else 0.9}",
    )
    rclpy.init()
    try:
        node = DockCheck(load_layout())
        ready(node)
        report = by_itself(node) if args.low_battery else on_command(node, args.docks)
        report["said"] = node.said
        report["collisions"] = node.collisions
        report["crashed_processes"] = simulation.crashed()
    finally:
        simulation.stop()
        rclpy.try_shutdown()

    steps = [d["passed"] for d in report["docks"]]
    if report["stop"]:
        steps.append(report["stop"]["passed"])
    report["passed"] = judge.run_passed(
        steps, report["collisions"], report["crashed_processes"], []
    )
    (args.out / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(f"passed={report['passed']} collisions={len(report['collisions'])}")
    raise SystemExit(0 if report["passed"] else 1)
