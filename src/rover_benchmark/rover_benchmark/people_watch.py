"""What the navigation checks record about people, and whether the robot gets stuck."""

import math

from rover_benchmark import judge
from rover_benchmark.nav_check import NavCheck

NEARBY = 1.0  # m: closer than this to a person is an encounter
CLOSE = 0.3  # m a passing robot should leave to a person
STUCK_RADIUS = 0.3  # m the robot stays within
STUCK_AFTER = 10.0  # s; looking around or replanning takes less


class PeopleWatch(NavCheck):
    def __init__(self, layout: dict, name: str = "nav_check"):
        super().__init__(layout, [], name)
        self.encounters = []
        self.open = {}  # name: the encounter going on
        self.walked = {}  # name: (t, x, y) of an earlier sighting, for the velocity
        self.velocity = {}
        self.anchor = None  # (t, x, y) where the robot has been since t
        self.stuck = []

    def on_dynamic_poses(self, msg):
        super().on_dynamic_poses(msg)
        now = self.now()
        for name, (x, y) in self.people.items():
            t, before_x, before_y = self.walked.get(name, (now, x, y))
            if now - t >= 0.3:
                self.velocity[name] = ((x - before_x) / (now - t), (y - before_y) / (now - t))
            if name not in self.walked or now - t >= 0.3:
                self.walked[name] = (now, x, y)

    def note_clearance(self, value: float, name: str):
        super().note_clearance(value, name)
        if name not in self.people:
            return
        if value > NEARBY:
            if name in self.open:
                self.encounters.append(self.open.pop(name))
            return
        encounter = self.open.setdefault(name, {"clearance": math.inf, "moving": None})
        if self.speed > judge.CAUTIOUS_SPEED:
            before = math.inf if encounter["moving"] is None else encounter["moving"]
            encounter["moving"] = round(min(value, before), 3)
        if encounter["clearance"] <= value:
            return
        x, y, yaw = self.truth
        dx, dy = self.people[name][0] - x, self.people[name][1] - y
        distance = math.hypot(dx, dy) or 1.0
        vx, vy = self.velocity.get(name, (0.0, 0.0))
        ahead = (math.cos(yaw) * dx + math.sin(yaw) * dy) / distance
        encounter.update(
            {
                "with": name,
                "t": self.stamp(),
                "clearance": round(value, 3),
                "at": [round(v, 2) for v in self.truth],
                "robot_speed": round(self.speed, 2),
                "robot_closing": round(self.speed * ahead, 2),
                "person_closing": round(-(vx * dx + vy * dy) / distance, 2),
            }
        )

    def on_truth(self, msg):
        super().on_truth(msg)
        now, here = self.now(), self.truth[:2]
        if self.anchor is None or math.dist(self.anchor[1:], here) > STUCK_RADIUS:
            self.release(now)
            self.anchor = (now, *here)

    def release(self, now: float):
        if self.anchor and now - self.anchor[0] > STUCK_AFTER:
            t, x, y = self.anchor
            self.stuck.append(
                {"t": round(t, 1), "seconds": round(now - t, 1), "at": [round(x, 1), round(y, 1)]}
            )

    def begin(self):
        """Forget what happened while everything was starting."""
        self.anchor, self.stuck, self.encounters, self.open = None, [], [], {}

    def summary(self) -> dict:
        self.release(self.now())
        self.encounters += self.open.values()
        self.open = {}
        moving = [e["moving"] for e in self.encounters if e["moving"] is not None]
        return {
            "stuck_seconds": round(sum(s["seconds"] for s in self.stuck), 1),
            "stuck": self.stuck,
            "passes": len(moving),
            f"passes_closer_than_{CLOSE}_m": sum(m < CLOSE for m in moving),
            "min_person_clearance_moving_m": min(moving, default=None),
            "encounters": sorted(self.encounters, key=lambda e: e["clearance"]),
            "collisions": self.collisions,
        }
