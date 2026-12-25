"""Orders and when they are due, in the local time of the computer. No ROS in here."""

from __future__ import annotations

import json
import time
from dataclasses import asdict, dataclass
from pathlib import Path

LIMIT = 20  # jobs
LATE = 300.0  # s; an order overdue by more, for example after a restart, is not carried out


@dataclass
class Job:
    order: str
    due: float  # seconds since 1970
    daily: str = ""  # "HH:MM" if it comes again every day


def next_time(clock: str, now: float) -> float:
    """The next moment the local clock shows "HH:MM"."""
    hour, minute = (int(v) for v in clock.split(":"))
    day = time.localtime(now)
    for offset in (0, 1):
        # mktime normalises the day and finds out about summer time itself.
        due = time.mktime(
            (day.tm_year, day.tm_mon, day.tm_mday + offset, hour, minute, 0, 0, 0, -1)
        )
        if due > now:
            break
    return due


def spoken(job: Job) -> str:
    if job.daily:
        return f"{job.order} every day at {job.daily}"
    return f"{job.order} at {time.strftime('%H:%M', time.localtime(job.due))}"


class Schedule:
    def __init__(self, path: Path) -> None:
        self._path = path
        try:
            self.jobs = [Job(**job) for job in json.loads(path.read_text())]
        except (OSError, ValueError, TypeError):
            self.jobs = []

    def request(self, when: str, order: str, now: float) -> str:
        """Carries out a request and returns what to say about it."""
        if when == "list":
            if not self.jobs:
                return "Nothing is scheduled."
            return "Scheduled: " + "; ".join(spoken(job) for job in self.jobs) + "."
        if when == "clear":
            self.jobs = []
            self._save()
            return "The schedule is empty now."
        if not when:
            return "In the morning or in the evening? Please say it again."
        if len(self.jobs) >= LIMIT:
            return "The schedule is full."
        kind, value = when.split(" ", 1)
        if kind == "in":
            job = Job(order, now + float(value))
        else:
            job = Job(order, next_time(value, now), value if kind == "daily" else "")
        self.jobs.append(job)
        self._save()
        return f"I will {spoken(job)}."

    def due(self, now: float) -> list[str]:
        """The orders to carry out now. Daily ones move on to tomorrow."""
        ready = [job for job in self.jobs if job.due <= now]
        if not ready:
            return []
        orders = [job.order for job in ready if now - job.due <= LATE]
        for job in ready:
            if job.daily:
                job.due = next_time(job.daily, now)
            else:
                self.jobs.remove(job)
        self._save()
        return orders

    def _save(self) -> None:
        self._path.parent.mkdir(parents=True, exist_ok=True)
        temporary = self._path.with_suffix(".tmp")
        temporary.write_text(json.dumps([asdict(job) for job in self.jobs]))
        temporary.replace(self._path)
