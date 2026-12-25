"""Send the robot to its charger from several places and judge every docking by ground truth.

    ros2 run rover_benchmark dock_check --out out/dock_check

Starts the simulation itself with an unknown building. The first docking starts where the robot is
switched on and includes finding the station; for the others the robot has to leave the charger and
drive away first. At the end it is stopped in the middle of the last metre. --docks N does only the
first N. Other runs, one at a time:

--low-battery  nobody asks for charging: the robot explores with a battery just above its limit and
               has to go by itself
--interrupted  "stop" while undocking, followed by a new command; a new goal on the way to the
               charger; and a drive that is put off for charging and finished after "carry on"
--patrol       the battery runs low in the middle of a patrol, and then is low before one begins:
               the robot charges and goes on by itself with the right stop
--person       somebody walks back and forth past the station while the robot docks

Exits 0 only if everything succeeds without touching anything.
"""

import argparse
import json
import math
import time
from pathlib import Path

import rclpy
import yaml
from rcl_interfaces.srv import SetParameters
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String

from rover_benchmark import geometry, judge
from rover_benchmark.sim import Simulation, Watcher, leave, load_layout, search_timeout
from rover_interfaces.msg import MissionStatus, VoiceCommand
from rover_interfaces.srv import SavePlace

# Where the dockings after the first start from, in world coordinates (x, y, yaw).
STARTS = {
    "warehouse": [(-2.0, -5.3, 0.0), (-9.0, 0.5, 1.57)],
    "warehouse_large": [(3.9, -6.6, 0.0), (-7.2, 2.7, 1.57)],
}
DRIVE_TIMEOUT = 180.0
STOP_TIMEOUT = 2.0
POSITION_TOLERANCE = 0.05  # m from the middle of the charging plate
ARRIVAL_RADIUS = 0.4  # m from where a drive was to end
CHARGE_CURRENT = 20.0  # A, as the battery starts with
QUICK_CHARGE = 2000.0  # A, to fill the battery in seconds
REDIRECTIONS = 4  # whether Nav2 takes the new goal is a matter of milliseconds
# Walks 1 m from the plates, across the robot's way in, and is back every few seconds.
PASSER_BY = {
    "warehouse": [[-10.4, -2.4], [-10.4, -6.8]],
    "warehouse_large": [[-6.3, -9.67], [-10.6, -9.67]],
}
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class DockCheck(Watcher):
    def __init__(self, layout: dict, starts: list):
        super().__init__("dock_check", layout)
        self.starts = starts
        self.status = None
        self.battery = None
        self.said = []
        self.goals = {}  # name: true (x, y) of the places it is sent to
        self.visits = []  # (place, metres driven since the last visit, true error) per arrival
        self.left_from = 0.0
        self.command = self.create_publisher(VoiceCommand, "voice/command", 10)
        self.save = self.create_client(SavePlace, "places/save")
        self.battery_parameters = self.create_client(SetParameters, "battery/set_parameters")
        self.nearest_person = math.inf  # clearance since the last docking began
        self.nearest_person_on_last_metre = math.inf
        self.create_subscription(
            MissionStatus, "mission/status", lambda m: setattr(self, "status", m), LATCHED
        )
        self.create_subscription(
            BatteryState, "battery_state", lambda m: setattr(self, "battery", m), 10
        )
        self.create_subscription(String, "voice/say", self.on_say, 50)

    def on_say(self, msg: String):
        self.said.append(msg.data)
        for name, where in self.goals.items():
            if msg.data == f"I've arrived at {name}.":
                error = math.dist(self.truth[:2], where)
                self.visits.append((name, round(self.driven - self.left_from, 1), round(error, 3)))
                self.left_from = self.driven
        print(f"[{self.stamp():7.1f}] robot: {msg.data}", flush=True)

    def note_clearance(self, value: float, name: str):
        super().note_clearance(value, name)
        if name in self.people:
            self.nearest_person = min(self.nearest_person, value)
            if self.on_last_metre():
                self.nearest_person_on_last_metre = min(self.nearest_person_on_last_metre, value)

    def on_last_metre(self) -> bool:
        docking = self.status and self.status.state == MissionStatus.DOCKING
        return bool(docking) and math.dist(self.truth[:2], self.plate()[:2]) < 1.0

    def set_battery(self, **values: float):
        parameters = [Parameter(k, value=float(v)).to_parameter_msg() for k, v in values.items()]
        request = self.battery_parameters.call_async(SetParameters.Request(parameters=parameters))
        done = self.wait_for(request.done, 10.0)
        if not done or not all(r.successful for r in request.result().results):
            raise RuntimeError(f"the battery did not accept {values}")

    def wait_for(self, condition, sim_timeout: float) -> bool:
        start, wall_deadline = self.now(), time.monotonic() + max(sim_timeout * 3, 10.0)
        while not condition():
            if self.now() - start > sim_timeout or time.monotonic() > wall_deadline:
                return False
            rclpy.spin_once(self, timeout_sec=0.05)
        return True

    def order(self, action: int, place: str = "", stops: tuple[str, ...] = ()):
        print(f"[{self.stamp():7.1f}] order: {action} {place} {' '.join(stops)}", flush=True)
        self.command.publish(
            VoiceCommand(action=action, place=place, confidence=1.0, stops=list(stops))
        )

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
        self.nearest_person = self.nearest_person_on_last_metre = math.inf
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

    def remember(self, name: str, x: float, y: float, yaw: float):
        """Saves a place in the robot's registry, to send it there like to any other."""
        self.goals[name] = (x, y)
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

    def drive_to(self, name: str, x: float, y: float, yaw: float) -> bool:
        self.remember(name, x, y, yaw)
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
        return self.stop(close)

    def undocking(self) -> bool:
        """Orders a drive and waits until the robot is on its way off the plate."""
        self.order(VoiceCommand.GO_TO, "start 2")
        return self.wait_for(
            lambda: (
                self.status.state == MissionStatus.UNDOCKING
                and math.dist(self.truth[:2], self.plate()[:2]) > 0.15
                and not self.still()
            ),
            30.0,
        )

    def stop(self, moving: bool) -> dict:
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
            "passed": judge.stop_passed(moving, stopped, seconds, moved, idle),
        }

    def arrival(self, driven: float, x: float, y: float) -> dict:
        """Judges a drive that began when `driven` metres were on the clock."""
        arrived = self.reaches(MissionStatus.SUCCEEDED, DRIVE_TIMEOUT)
        self.wait_for(self.still, 5.0)
        driven, error = self.driven - driven, math.dist(self.truth[:2], (x, y))
        return {
            "arrived": arrived,
            "distance_driven": round(driven, 2),
            "position_error": round(error, 3),
            "passed": arrived and judge.arrival_passed(driven, error, ARRIVAL_RADIUS),
        }

    def redirected(self, name: str, x: float, y: float) -> dict:
        """Sends the robot somewhere else while Nav2 still drives it to the charger."""
        said, begin = len(self.said), self.driven
        self.order(VoiceCommand.CHARGE)
        driving = self.wait_for(lambda: self.driven - begin > 1.0, 60.0)
        self.order(VoiceCommand.GO_TO, name)
        result = self.arrival(begin, x, y)
        # A goal that Nav2 throws out costs the only retry, even if the drive succeeds in the end.
        result["retries"] = sum("snag" in text for text in self.said[said:])
        result["passed"] = result["passed"] and driving and not result["retries"]
        return result

    def put_off(self, name: str, x: float, y: float, yaw: float) -> dict:
        """Lets the battery run low in the middle of a drive and has it finished after charging."""
        self.remember(name, x, y, yaw)
        said, begin = len(self.said), self.driven
        self.order(VoiceCommand.GO_TO, name)
        self.wait_for(lambda: self.driven - begin > 2.0, 60.0)
        self.set_battery(level=0.19)
        docking = self.dock(DRIVE_TIMEOUT)
        self.set_battery(charge_current=QUICK_CHARGE)
        self.wait_for(lambda: self.battery.percentage >= 1.0, 60.0)
        paused = self.wait_for(lambda: self.status.state == MissionStatus.PAUSED, 5.0)
        on_plate = self.truth
        self.wait_for(lambda: False, 5.0)
        waited = paused and self.status.state == MissionStatus.PAUSED and self.charging()
        waited = waited and math.dist(on_plate[:2], self.truth[:2]) < judge.MAX_DRIFT
        begin = self.driven
        self.order(VoiceCommand.RESUME)
        arrival = self.arrival(begin, x, y)
        warned = any("battery is low" in text for text in self.said[said:])
        return {
            "docking": docking,
            "battery": round(self.battery.percentage, 3),
            "warned": warned,
            "waited_when_full": waited,
            "resumed_drive": arrival,
            "passed": judge.put_off_passed(warned, docking["passed"], waited, arrival["passed"]),
        }

    def patrol(self, stops: tuple[str, ...], charge_after: int) -> dict:
        """One round. `charge_after`: the stop after which the robot has to go and charge.

        Nobody says anything until it has been everywhere and is on its way to the first stop again.
        """
        said, self.visits, self.left_from = len(self.said), [], self.driven
        self.order(VoiceCommand.PATROL, stops[0], stops)
        self.wait_for(lambda: len(self.visits) >= charge_after, DRIVE_TIMEOUT * charge_after)
        if self.battery.percentage > 0.2:
            begin = self.driven
            self.wait_for(lambda: self.driven - begin > 2.0, 60.0)
            self.set_battery(level=0.19)
        docking = self.dock(DRIVE_TIMEOUT)
        visits_before = len(self.visits)
        self.set_battery(charge_current=QUICK_CHARGE)
        self.wait_for(lambda: self.status.state == MissionStatus.NAVIGATING, 90.0)
        going_on = [self.status.place, *self.status.remaining]
        battery = self.battery.percentage
        self.wait_for(lambda: len(self.visits) >= len(stops), DRIVE_TIMEOUT * len(stops))
        self.set_battery(charge_current=CHARGE_CURRENT)
        visits = list(self.visits)
        warned = any("battery is low" in text for text in self.said[said:])
        return {
            "docking": docking,
            "visits_before": visits_before,
            "battery": round(battery, 3),
            "went_on_with": going_on,
            "visits": visits,
            "passed": docking["passed"]
            and warned
            and visits_before == charge_after
            and going_on == [*stops[charge_after:], *stops[:charge_after]]
            and judge.tour_passed(stops, visits, ARRIVAL_RADIUS),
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
    node.watch_sensors()


def show(result: dict) -> dict:
    print(json.dumps(result), flush=True)
    return result


def on_command(node: DockCheck, docks: int) -> dict:
    node.order(VoiceCommand.CHARGE)
    results = [show(node.dock(search_timeout(node.layout)))]
    for i, start in enumerate(node.starts[: docks - 1], start=2):
        if not node.drive_to(f"start {i}", *start):
            results.append({"from": list(start), "docked": False, "passed": False})
            continue
        node.order(VoiceCommand.CHARGE)
        results.append(show(node.dock(DRIVE_TIMEOUT)))
    away = node.drive_to("start 2", *node.starts[0])
    stop = show(node.stop_on_the_way_in() if away else {"passed": False})
    return {"docks": results, "stop": stop}


def by_itself(node: DockCheck) -> dict:
    node.order(VoiceCommand.EXPLORE)
    result = node.dock(search_timeout(node.layout))
    result["battery"] = round(node.battery.percentage, 3)
    return {"docks": [show(result)]}


def interrupted(node: DockCheck) -> dict:
    node.order(VoiceCommand.CHARGE)
    docks = [show(node.dock(search_timeout(node.layout)))]
    node.remember("start 2", *node.starts[0])

    # Stopped half off the plate, and back onto it.
    stop = show(node.stop(node.undocking()))
    node.order(VoiceCommand.CHARGE)
    docks.append(show(node.dock(DRIVE_TIMEOUT)))

    # The next command in the same breath, while the undocking is still being cancelled.
    moving = node.undocking()
    begin = node.driven
    node.order(VoiceCommand.STOP)
    node.order(VoiceCommand.GO_TO, "start 2")
    drive = node.arrival(begin, *node.starts[0][:2])
    drive["passed"] = drive["passed"] and moving
    show(drive)

    node.remember("start 3", *node.starts[1])
    goals = [("start 3", *node.starts[1][:2]), ("start 2", *node.starts[0][:2])]
    redirected = [show(node.redirected(*goals[i % 2])) for i in range(REDIRECTIONS)]
    put_off = show(node.put_off("start 3", *node.starts[1]))
    return {
        "docks": docks,
        "stop_while_undocking": stop,
        "command_right_after_stop": drive,
        "redirected": redirected,
        "put_off": put_off,
    }


def on_patrol(node: DockCheck) -> dict:
    node.order(VoiceCommand.CHARGE)
    docks = [show(node.dock(search_timeout(node.layout)))]
    x, y, yaw = (node.layout["start"][k] for k in ("x", "y", "yaw"))
    stops = ("start 1", "start 2", "start 3")
    for name, pose in zip(stops, [(x, y, yaw), *node.starts], strict=True):
        node.remember(name, *pose)
    # Low on the way to the third stop: it breaks off and drives to that one afterwards.
    on_the_way = show(node.patrol(stops, charge_after=2))
    stop = show(node.stop(node.wait_for(lambda: not node.still(), 30.0)))
    # Low from the beginning: the person's order comes first, but only up to the next stop.
    node.set_battery(level=0.15)
    node.wait_for(lambda: "until you tell me to charge" in node.said[-1], 10.0)
    between = show(node.patrol(stops[1:], charge_after=1))
    return {"docks": docks, "low_on_the_way": on_the_way, "stop": stop, "low_before": between}


def with_a_person(node: DockCheck) -> dict:
    results = []
    for away in (False, True):
        if away and not node.drive_to("start 2", *node.starts[0]):
            results.append({"from": list(node.starts[0]), "docked": False, "passed": False})
            break
        node.order(VoiceCommand.CHARGE)
        result = node.dock(search_timeout(node.layout))
        for name in ("nearest_person", "nearest_person_on_last_metre"):
            clearance = getattr(node, name)
            result[name] = round(clearance, 3) if math.isfinite(clearance) else None
        near = judge.walked_past(node.nearest_person_on_last_metre)
        result["passed"] = result["passed"] and near
        results.append(show(result))
    return {"docks": results}


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--out", type=Path, default=Path("out/dock_check"))
    parser.add_argument("--layout", choices=STARTS, default="warehouse")
    parser.add_argument("--docks", type=int, choices=(1, 2, 3), default=3)
    parser.add_argument("--seed", type=int, default=1, help="odometry and IMU noise")
    other = parser.add_mutually_exclusive_group()
    other.add_argument("--low-battery", action="store_true")
    other.add_argument("--interrupted", action="store_true")
    other.add_argument("--patrol", action="store_true")
    other.add_argument("--person", action="store_true")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    layout = load_layout(args.layout)
    if args.person:
        route = PASSER_BY[args.layout]
        layout["people"].append({"name": "passer_by", "speed": 0.6, "route": route})
    layout_file = args.out.resolve() / "layout.yaml"
    layout_file.write_text(yaml.safe_dump(layout))
    simulation = Simulation(
        args.out / "launch.log",
        "speech:=false",
        "rosbridge:=false",
        f"layout:={layout_file}",
        f"seed:={args.seed}",
        f"battery_level:={0.205 if args.low_battery else 0.9}",
    )
    rclpy.init()
    node = None
    try:
        node = DockCheck(layout, STARTS[args.layout])
        ready(node)
        if args.low_battery:
            report = by_itself(node)
        elif args.interrupted:
            report = interrupted(node)
        elif args.patrol:
            report = on_patrol(node)
        elif args.person:
            report = with_a_person(node)
        else:
            report = on_command(node, args.docks)
        steps = []
        for part in report.values():
            steps += [step["passed"] for step in (part if isinstance(part, list) else [part])]
        report["said"] = node.said
        report["collisions"] = node.collisions
        report["camera"] = node.sensor_report()
        moving = node.person_clearance_moving
        report["min_person_clearance_moving_m"] = (
            round(moving, 3) if math.isfinite(moving) else None
        )
        report["crashed_processes"] = simulation.crashed()
    finally:
        simulation.stop()
        leave(node)

    report["passed"] = judge.run_passed(
        steps,
        report["collisions"],
        report["crashed_processes"],
        [],
        report["camera"]["blind"],
    )
    (args.out / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(f"passed={report['passed']} collisions={len(report['collisions'])}")
    raise SystemExit(0 if report["passed"] else 1)
