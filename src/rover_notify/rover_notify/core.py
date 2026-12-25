"""When to tell somebody, and how to send it. No ROS in here."""

from __future__ import annotations

import json
import math
import queue
import threading
import urllib.request
from collections.abc import Callable
from urllib.parse import urlsplit

# rover_interfaces/msg/MissionStatus
NAVIGATING, EXPLORING, SUCCEEDED, FAILED = 1, 2, 4, 5
MOVING = {NAVIGATING, EXPLORING}
EVENTS = {SUCCEEDED: "mission_finished", FAILED: "mission_failed"}


class Watch:
    """Turns mission states and positions into events, each reported once."""

    def __init__(self, stuck_after: float = 60.0, stuck_radius: float = 0.3) -> None:
        self._after, self._radius = stuck_after, stuck_radius
        self._state: int | None = None
        self._place = ""
        self._anchor: tuple[float, float, float] | None = None  # x, y and since when
        self._told = False

    def status(self, state: int, place: str, detail: str) -> dict | None:
        before, self._state = self._state, state
        self._place = place or self._place
        if state not in MOVING:
            self._anchor, self._told = None, False
        # Only a change from something else counts: the status is repeated.
        if state in EVENTS and before is not None and before != state:
            return {"event": EVENTS[state], "place": place, "detail": detail}
        return None

    def position(self, x: float, y: float, now: float) -> dict | None:
        if self._state not in MOVING:
            return None
        anchor = self._anchor
        if anchor is None or math.dist((x, y), anchor[:2]) > self._radius or now < anchor[2]:
            self._anchor, self._told = (x, y, now), False
        elif not self._told and now - anchor[2] >= self._after:
            self._told = True
            detail = f"moved less than {self._radius} m in {self._after:.0f} s"
            return {"event": "robot_stuck", "place": self._place, "detail": detail}
        return None


def valid(url: str) -> bool:
    parts = urlsplit(url)
    return parts.scheme in ("http", "https") and bool(parts.hostname)


class Sender:
    """Posts events as JSON from a thread of its own, so that a slow server delays nothing."""

    def __init__(self, url: str, report: Callable[[str], None], timeout: float = 5.0) -> None:
        self._url, self._report, self._timeout = url, report, timeout
        self._queue: queue.Queue = queue.Queue(maxsize=20)
        threading.Thread(target=self._run, daemon=True).start()

    def send(self, event: dict) -> None:
        try:
            self._queue.put_nowait(event)
        except queue.Full:
            self._report(f"dropped {event['event']}: too many are waiting")

    def wait(self) -> None:
        self._queue.join()

    def _run(self) -> None:
        while True:
            event = self._queue.get()
            request = urllib.request.Request(
                self._url,
                data=json.dumps(event).encode(),
                headers={"Content-Type": "application/json", "User-Agent": "voice-rover"},
            )
            try:
                urllib.request.urlopen(request, timeout=self._timeout).close()
                self._report(f"sent {event['event']}")
            except (OSError, ValueError) as error:
                # The address may hold a secret token, so only the kind of error is logged.
                self._report(f"could not send {event['event']}: {type(error).__name__}")
            self._queue.task_done()
