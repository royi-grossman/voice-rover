"""The robot's numbers in the form Prometheus reads. No ROS in here."""

from __future__ import annotations

import math

from prometheus_client import CollectorRegistry, Counter, Gauge

# rover_interfaces/msg/MissionStatus
STATES = {
    0: "idle",
    1: "navigating",
    2: "exploring",
    3: "paused",
    4: "succeeded",
    5: "failed",
    6: "docking",
    7: "charging",
    8: "undocking",
    9: "following",
    20: "handling",
}
OUTCOMES = {4: "succeeded", 5: "failed"}


class Metrics:
    def __init__(self) -> None:
        self.registry = CollectorRegistry()
        own = {"registry": self.registry}
        self.distance = Counter("rover_distance_metres", "Driven, by wheels and IMU", **own)
        self.missions = Counter("rover_missions", "Ended missions", ["outcome"], **own)
        self.commands = Counter("rover_commands", "Voice and typed commands", **own)
        self.scans = Counter("rover_lidar_scans", "Lidar messages received", **own)
        self.battery = Gauge("rover_battery_ratio", "Simulated battery, 0 to 1", **own)
        self.remaining = Gauge("rover_goal_distance_metres", "Left to the goal", **own)
        self.state = Gauge("rover_mission_state", "1 for the current state", ["state"], **own)
        for outcome in OUTCOMES.values():
            self.missions.labels(outcome)
        for name in STATES.values():
            self.state.labels(name).set(0)
        self.battery.set(math.nan)
        self._state: int | None = None
        self._position: tuple[float, float] | None = None

    def status(self, state: int, distance_remaining: float) -> None:
        # The status is repeated: only a change into an end counts, and not the one latched
        # from before this node started.
        if state in OUTCOMES and self._state not in (None, state):
            self.missions.labels(OUTCOMES[state]).inc()
        self._state = state
        for number, name in STATES.items():
            self.state.labels(name).set(1 if number == state else 0)
        if math.isfinite(distance_remaining):
            self.remaining.set(max(0.0, distance_remaining))

    def position(self, x: float, y: float) -> None:
        """In the odometry frame: corrections of the map must not count as driving."""
        if self._position is not None:
            step = math.dist(self._position, (x, y))
            if math.isfinite(step) and step < 1.0:  # more is a reset, not driving
                self.distance.inc(step)
        self._position = (x, y)
