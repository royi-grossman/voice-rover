"""Several places in one command, typed, from an unknown map and judged against ground truth.

    ros2 run rover_benchmark tour_check --out out/tour_check

Starts the simulation itself. The robot visits two areas it has never seen, is paused between two
stops, patrols two rounds and is stopped while driving, and is asked for a place that does not
exist. Exits 0 only if every step succeeds without touching anything.
"""

import argparse
import json
from pathlib import Path

import rclpy
from std_msgs.msg import String

from rover_benchmark import judge
from rover_benchmark.scenario import (
    AREA_RADIUS,
    ARRIVED,
    EXPLORING,
    HOME_RADIUS,
    SEARCH_TIMEOUT,
    Scenario,
    StepFailed,
    run,
)
from rover_benchmark.sim import Simulation, load_layout
from rover_interfaces.msg import MissionStatus, VoiceCommand

FIRST, SECOND = "area a", "area c"
STANDS_FOR = 10.0  # simulated seconds a stopped robot is watched
ENDED = (ARRIVED, MissionStatus.FAILED, MissionStatus.IDLE)


class TourCheck(Scenario):
    def __init__(self, layout: dict):
        super().__init__(layout)
        self.visits = []  # (place, metres driven since the last visit, true error) per arrival
        self.left_from = 0.0

    def on_say(self, msg: String):
        super().on_say(msg)
        text = msg.data.lower()
        if "back where i started" in text:
            self.arrived("home", self.home_error())
        for sign in self.layout["signs"]:
            if f"arrived at {sign['name']}." in text:
                self.arrived(sign["name"], self.area_error(sign["name"]))

    def arrived(self, place: str, error: float) -> None:
        self.visits.append((place, round(self.driven - self.left_from, 1), round(error, 2)))
        self.left_from = self.driven

    def remaining(self) -> list[str]:
        return [name.lower() for name in self.status.remaining]

    def set_off(self, text: str, action: int, place: str) -> None:
        self.visits, self.left_from = [], self.driven
        self.say(text, action, place)
        if not self.spin_until(lambda: self.status.state not in ENDED, 10):
            raise StepFailed("the robot did not set off")

    def await_visits(self, count: int) -> None:
        """Waits for so many arrivals, or for the mission to end without them."""
        if not self.spin_until(
            lambda: len(self.visits) >= count or self.status.state in ENDED,
            SEARCH_TIMEOUT * count,
        ):
            raise StepFailed(f"{len(self.visits)} of {count} stops: {self.visits}")
        self.wait(2.0)  # for the announcement and the next status

    # -- steps ----------------------------------------------------------------------------------

    def tour_of_unseen(self) -> dict:
        known = [name for name in (FIRST, SECOND) if name in self.places]
        since = len(self.statuses)
        self.set_off("go to area A and then area C", VoiceCommand.GO_TO, FIRST)
        ahead = self.remaining()
        self.await_visits(2)
        explored = any(state == EXPLORING for _, state, _ in self.statuses[since:])
        return {
            "ok": not known
            and explored
            and ahead == [SECOND]
            and self.status.state == ARRIVED
            and judge.tour_passed((FIRST, SECOND), self.visits, AREA_RADIUS),
            "known_before": known,
            "explored": explored,
            "remaining_at_start": ahead,
            "visits": self.visits,
        }

    def pause_between_stops(self) -> dict:
        self.set_off("go to area A, then area C and then home", VoiceCommand.GO_TO, FIRST)
        self.await_visits(1)
        self.moving_towards(SECOND, 1.0)
        self.say("pause", VoiceCommand.PAUSE)
        stopped = self.spin_until(self.still, 10)
        reaction = round(max((self.still_since or self.now()) - self.first_ended, 0.0), 2)
        drift = self.drift(5.0)
        paused = stopped and self.status.state == MissionStatus.PAUSED
        ahead = self.remaining()
        self.say("carry on", VoiceCommand.RESUME)
        self.await_visits(3)
        return {
            "ok": paused
            and judge.pause_passed(reaction)
            and drift < judge.MAX_DRIFT
            and ahead == ["home"]
            and self.status.state == ARRIVED
            and judge.tour_passed(
                (FIRST, SECOND, "home"), self.visits, min(AREA_RADIUS, HOME_RADIUS)
            ),
            "pause_reaction_s": reaction,
            "drift_while_paused_m": round(drift, 2),
            "remaining_while_paused": ahead,
            "visits": self.visits,
        }

    def patrol_until_stopped(self) -> dict:
        self.set_off("patrol areas A and C", VoiceCommand.PATROL, FIRST)
        self.await_visits(4)
        visits = list(self.visits)
        self.moving_towards(FIRST, 1.5)
        result = self.stop_driving(STANDS_FOR)
        result["ok"] = (
            result["ok"]
            and not self.remaining()
            and judge.tour_passed((FIRST, SECOND) * 2, visits, AREA_RADIUS)
        )
        return {**result, "visits": visits}

    def unknown_name(self) -> dict:
        said = len(self.said)
        self.say("go to area A and then the kitchen", VoiceCommand.UNKNOWN, "kitchen")
        drift = self.drift(STANDS_FOR)
        answered = self.heard_since(said, "kitchen")
        return {
            "ok": judge.asked_passed(answered, drift, self.status.state == MissionStatus.IDLE),
            "answer": [text for _, text in self.said[said:]],
            "drift_m": round(drift, 2),
        }

    def run(self, variant: dict) -> list[dict]:
        return self.run_steps(
            [
                ("go to two unseen areas", self.tour_of_unseen),
                ("pause and carry on between two stops", self.pause_between_stops),
                ("patrol two rounds, then stop", self.patrol_until_stopped),
                ("an unknown name in the list", self.unknown_name),
            ]
        )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("out/tour_check"))
    parser.add_argument("--seed", type=int, default=1, help="odometry and IMU noise")
    parser.add_argument("--no-people", action="store_true")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    layout = load_layout()
    simulation = Simulation(
        args.out / "launch.log",
        f"seed:={args.seed}",
        f"people:={'false' if args.no_people else 'true'}",
    )
    rclpy.init()
    node = None
    try:
        node = TourCheck(layout)
        report = run(node, {})
        report["crashed_processes"] = simulation.crashed()
    finally:
        if node:
            node.save_images(args.out)
        simulation.stop()
        rclpy.try_shutdown()

    people = [] if args.no_people else [p["name"] for p in layout["people"]]
    report["passed"] = judge.run_passed(
        [s["ok"] for s in report["steps"]],
        report["collisions"],
        report["crashed_processes"],
        judge.missing_people(people, report["people_observed"]),
        report["camera"]["blind"],
    )
    (args.out / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(
        f"passed={report['passed']} steps={report['steps_passed']}/{report['steps_total']} "
        f"collisions={len(report['collisions'])} rtf={report['real_time_factor']}"
    )
    raise SystemExit(0 if report["passed"] else 1)
