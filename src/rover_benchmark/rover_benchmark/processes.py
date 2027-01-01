"""What the programs of a simulation use: processor time by program and robot, and memory.

Read from /proc. Everything a launch file starts stays in the terminal session of the launch, so
that is how its programs are found.
"""

from __future__ import annotations

import contextlib
import os
import re
from collections import Counter
from pathlib import Path

PROC = Path("/proc")
TICKS = os.sysconf("SC_CLK_TCK")  # of processor time in a second
ROBOT = re.compile(r"__ns:=/(robot_\d+)")
SHARED = "shared"  # programs that are there once for all robots
GAZEBO = "gazebo"


def name_of(words: list[str]) -> tuple[str, str]:
    """(program, robot) from a command line."""
    line = " ".join(words)
    found = ROBOT.search(line)
    robot = found[1] if found else SHARED
    if "gz sim" in line or any(Path(word).name == "gz-sim-server" for word in words[:2]):
        return GAZEBO, SHARED
    # A Python program is the second word, after the interpreter.
    for word in words[:3]:
        if "/lib/" in word and not Path(word).name.startswith("python"):
            return Path(word).name, robot
    if "launch" in words[:4]:
        return "ros2 launch", SHARED
    return Path(words[0]).name if words else "", robot


def fields(stat: str) -> tuple[str, list[str]]:
    """The name in a stat file, which may hold anything, and the fields after it."""
    head, _, tail = stat.rpartition(")")
    return head.partition("(")[2], tail.split()


def ticks(after: list[str]) -> int:
    """User and system time."""
    return int(after[11]) + int(after[12])


def of_session(session: int) -> dict[int, tuple[str, str]]:
    """Program and robot of every process of a terminal session."""
    found = {}
    for entry in PROC.glob("[0-9]*"):
        with contextlib.suppress(OSError):  # it may end while we look
            _, after = fields((entry / "stat").read_text())
            words = (entry / "cmdline").read_bytes().decode(errors="replace").split("\0")
            if int(after[3]) == session and words[0]:
                found[int(entry.name)] = name_of(words)
    return found


def threads(pid: int) -> dict[int, tuple[str, int]]:
    """Name and ticks of every thread."""
    found = {}
    for entry in (PROC / str(pid) / "task").glob("[0-9]*"):
        with contextlib.suppress(OSError):
            name, after = fields((entry / "stat").read_text())
            found[int(entry.name)] = name, ticks(after)
    return found


class Usage:
    """Processor time since this was made. A program that starts later counts from its start."""

    def __init__(self, session: int):
        self.session = session
        self.before = self.used()

    def used(self) -> dict[int, tuple[tuple[str, str], int]]:
        found = {}
        for pid, name in of_session(self.session).items():
            with contextlib.suppress(OSError):
                _, after = fields((PROC / str(pid) / "stat").read_text())
                found[pid] = name, ticks(after)
        return found

    def seconds(self) -> Counter:
        """By (program, robot)."""
        total = Counter()
        for pid, (name, now) in self.used().items():
            total[name] += (now - self.before.get(pid, (name, 0))[1]) / TICKS
        return total


def proportional_mb(pid: int) -> float:
    """Memory of a process, in which what it shares with others counts only for its part."""
    for line in (PROC / str(pid) / "smaps_rollup").read_text().splitlines():
        if line.startswith("Pss:"):
            return int(line.split()[1]) / 1024.0
    return 0.0


def memory(session: int) -> Counter:
    """MB by (program, robot)."""
    total = Counter()
    for pid, name in of_session(session).items():
        with contextlib.suppress(OSError):
            total[name] += proportional_mb(pid)
    return total


def machine() -> dict:
    """The computer, to tell one of GitHub's from another."""
    text = (PROC / "cpuinfo").read_text()
    model = re.search(r"^model name\s*:\s*(.+)$", text, re.MULTILINE)
    kb = int(re.search(r"MemTotal:\s+(\d+)", (PROC / "meminfo").read_text())[1])
    return {
        "processor": model[1].strip() if model else "unknown",
        "cores": len(os.sched_getaffinity(0)),
        "memory_gb": round(kb / 1024**2, 1),
    }
