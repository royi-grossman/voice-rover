"""Turns commands, mission states and positions into a log in SQLite. No ROS in here.

A mission is one stretch of the robot being busy: it starts when the mission state says so and
ends when the robot arrives, fails, is stopped or is sent somewhere else.
"""

from __future__ import annotations

import json
import math
import sqlite3

# rover_interfaces/msg/MissionStatus
IDLE, NAVIGATING, EXPLORING, PAUSED, SUCCEEDED, FAILED, DOCKING, CHARGING, UNDOCKING = range(9)
FOLLOWING = 9
HANDLING = 20
BUSY = {NAVIGATING, EXPLORING, DOCKING, UNDOCKING, FOLLOWING, HANDLING}
OUTCOMES = {IDLE: "stopped", SUCCEEDED: "done", FAILED: "failed", CHARGING: "charging"}
# rover_interfaces/msg/VoiceCommand: GO_TO, EXPLORE, RETURN_HOME, PATROL, CHARGE,
# FOLLOW, DELIVER
MOVES = {1, 2, 9, 10, 11, 12, 20}
FRESH = 10.0  # s for which a command explains what the robot starts to do
ROUTE_STEP = 0.2  # m between the points of a route

SCHEMA = """
CREATE TABLE IF NOT EXISTS commands(
    id INTEGER PRIMARY KEY, at REAL, text TEXT, action INTEGER, place TEXT, confidence REAL);
CREATE TABLE IF NOT EXISTS missions(
    id INTEGER PRIMARY KEY, started REAL, seconds REAL, metres REAL, command TEXT,
    places TEXT, outcome TEXT, route TEXT);
"""


class History:
    def __init__(self, path: str) -> None:
        self._db = sqlite3.connect(path)
        self._db.executescript(SCHEMA)
        # Whatever still says running was cut off with the last launch.
        self._db.execute("UPDATE missions SET outcome='interrupted' WHERE outcome='running'")
        self._db.commit()
        self._open: int | None = None
        self._command: tuple[str, float] | None = None  # text and time of the last order to move
        self._since = self._metres = 0.0
        self._places: list[str] = []
        self._route: list[tuple[float, float]] = []

    @property
    def busy(self) -> bool:
        return self._open is not None

    def command(self, text, action, place, confidence, now: float, wall: float) -> None:
        self._db.execute(
            "INSERT INTO commands(at, text, action, place, confidence) VALUES(?,?,?,?,?)",
            (wall, text, action, place, confidence),
        )
        self._db.commit()
        if action in MOVES:
            self._command = (text, now)

    def status(self, state: int, place: str, now: float, wall: float) -> bool:
        """Returns whether the log changed."""
        ordered = self._command is not None and now - self._command[1] < FRESH
        changed = False
        if self._open is not None:
            if state in OUTCOMES:
                self._close(OUTCOMES[state], now)
                return True
            last = self._places[-1] if self._places else ""
            explores = state == EXPLORING and not place and bool(last)
            follows = state == FOLLOWING
            if ordered and (explores or follows or (place and place != last)):
                self._close("replaced", now)
                changed = True
            elif place and place != last:
                self._places.append(place)
                self.save(now)
                return True
        if self._open is None and state in BUSY:
            text = self._command[0] if ordered else ""
            self._since, self._metres, self._route = now, 0.0, []
            self._places = [place] if place else []
            cursor = self._db.execute(
                "INSERT INTO missions(started, seconds, metres, command, places, outcome, route)"
                " VALUES(?,0,0,?,?,'running','[]')",
                (wall, text, json.dumps(self._places)),
            )
            self._open = cursor.lastrowid
            self._db.commit()
            self._command = None
            return True
        elif ordered and place and place == self._places[-1]:
            self._command = None  # the order did not send the robot anywhere new
        return changed

    def drove(self, metres: float) -> None:
        if self._open is not None:
            self._metres += metres

    def at(self, x: float, y: float) -> None:
        if self._open is None:
            return
        if not self._route or math.dist(self._route[-1], (x, y)) >= ROUTE_STEP:
            self._route.append((round(x, 2), round(y, 2)))

    def save(self, now: float, outcome: str = "running") -> None:
        if self._open is None:
            return
        self._db.execute(
            "UPDATE missions SET seconds=?, metres=?, places=?, outcome=?, route=? WHERE id=?",
            (
                round(now - self._since, 1),
                round(self._metres, 2),
                json.dumps(self._places),
                outcome,
                json.dumps(self._route),
                self._open,
            ),
        )
        self._db.commit()

    def _close(self, outcome: str, now: float) -> None:
        self.save(now, outcome)
        self._open = None

    def recent(self, missions: int = 30, commands: int = 30, points: int = 120) -> dict:
        """The newest first, routes thinned to what a small picture can show."""
        found = []
        for row in self._db.execute(
            "SELECT id, started, seconds, metres, command, places, outcome, route"
            " FROM missions ORDER BY id DESC LIMIT ?",
            (missions,),
        ):
            route = json.loads(row[7])
            step = max(1, math.ceil(len(route) / points))
            thinned = route[::step] + (route[-1:] if route and (len(route) - 1) % step else [])
            keys = ("id", "started", "seconds", "metres", "command")
            found.append(
                dict(zip(keys, row[:5], strict=True))
                | {"places": json.loads(row[5]), "outcome": row[6], "route": thinned}
            )
        said = [
            {"at": at, "text": text}
            for at, text in self._db.execute(
                "SELECT at, text FROM commands ORDER BY id DESC LIMIT ?", (commands,)
            )
        ]
        return {"missions": found, "commands": said}
