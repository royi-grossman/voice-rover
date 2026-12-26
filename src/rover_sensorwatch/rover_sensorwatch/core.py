"""Which sensors are silent, and what the robot does about it. No ROS in here.

The written rule:
    lidar or depth camera silent   stand still: without them the robot cannot see what is ahead
    camera or IMU silent           go on slowly: it loses signs and people's faces, or knows its
                                   turning only from the wheels
A sensor counts as back after it has delivered without a gap for two seconds.
"""

from __future__ import annotations

from dataclasses import dataclass

STOP, SLOW = "stop", "slow"
BACK_AFTER = 2.0  # s of steady data


@dataclass(frozen=True)
class Sensor:
    name: str
    rule: str
    timeout: float  # s without a message before it counts as silent


SENSORS = (
    Sensor("lidar", STOP, 1.0),
    Sensor("depth camera", STOP, 1.5),
    Sensor("camera", SLOW, 1.5),
    Sensor("IMU", SLOW, 0.5),
)


class Watch:
    def __init__(self, sensors: tuple[Sensor, ...] = SENSORS) -> None:
        self.sensors = {s.name: s for s in sensors}
        self._last: dict[str, float] = {}
        self._since: dict[str, float] = {}  # start of the current unbroken stretch
        self.missing: set[str] = set()

    def heard(self, name: str, now: float) -> None:
        if now - self._last.get(name, -1e9) > self.sensors[name].timeout:
            self._since[name] = now
        self._last[name] = now

    def check(self, now: float) -> tuple[list[str], list[str]]:
        """(sensors just lost, sensors just back). One never heard of is not watched yet."""
        lost, back = [], []
        for name, sensor in self.sensors.items():
            if name not in self._last:
                continue
            silent = now - self._last[name] > sensor.timeout
            if silent and name not in self.missing:
                self.missing.add(name)
                lost.append(name)
            elif not silent and name in self.missing and now - self._since[name] >= BACK_AFTER:
                self.missing.discard(name)
                back.append(name)
        return lost, back

    def rule(self) -> str:
        """What applies now: stop, slow or nothing ("")."""
        rules = {self.sensors[name].rule for name in self.missing}
        return STOP if STOP in rules else SLOW if rules else ""


def spoken(names: list[str]) -> str:
    said = [f"the {n}" for n in names]
    return said[0] if len(said) == 1 else f"{', '.join(said[:-1])} and {said[-1]}"


def report(lost: list[str], back: list[str], rule: str) -> list[str]:
    """What the robot says about a change."""
    sentences = []
    if lost:
        doing = {
            STOP: "I'm standing still until it is back.",
            SLOW: "I'll go slowly until it is back.",
        }[rule]
        sentences.append(f"I've lost {spoken(lost)}. {doing}")
    if back:
        said = spoken(back)
        sentences.append(f"{said[0].upper()}{said[1:]} {'is' if len(back) == 1 else 'are'} back.")
    return sentences
