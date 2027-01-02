"""A round: the checks that together say whether the robot still works.

The plain ones render little and run side by side on GitHub (.github/workflows/checks.yml). The
detailed ones need a graphics card: without one a minute of the robot takes eight. They run one
after the other on a computer that has one: `make detailed GPU=1`.

This file needs nothing but Python, because GitHub also calls it outside the container.
"""

from __future__ import annotations

import argparse
import contextlib
import json
import math
import os
import re
import shlex
import signal
import subprocess
import sys
import time
from pathlib import Path

PLAIN = {
    "explore": "explore_check --seed 1",
    "deliver": "arm_check --seed 1",
    "surprise": "arm_surprise",
    "pile": "pile_check",
    "pile-mixed": "pile_check --mixed",
    "scenario-0": "scenario --variant 0 --input audio",
    "scenario-1": "scenario --variant 1 --input audio",
    "scenario-2": "scenario --variant 2 --input audio",
    "dock-1": "dock_check --seed 1",
    "dock-2": "dock_check --seed 2",
    "lane": "lane_check",
    "fleet": "fleet_check",
    # The seeds of the runs with one robot in the same hall. One robot took 2069 s: whoever is not
    # done after 2400 s has failed, and still writes its report within the time GitHub gives it.
    **{
        f"fleet_explore-{seed}": f"fleet_explore_check --seed {seed} --limit 2400 --then-fleet"
        for seed in (1, 2, 3)
    },
}
# These only measure, and run when they are named: how fast the simulator is with so many robots and
# boxes. All sixteen: --only "$(echo load-{1,2,3,4}-{0,50,150,300})"
ON_REQUEST = {
    f"load-{robots}-{boxes}": f"load_check --robots {robots} --boxes {boxes}"
    for robots in (1, 2, 3, 4)
    for boxes in (0, 50, 150, 300)
}
# What a saving of fleet.launch.py brings, against the same case without it: load-2-300-fixed_boxes.
ON_REQUEST |= {
    f"load-{robots}-300-{saving}": f"load_check --robots {robots} --boxes 300 --savings {saving}"
    for robots in (2, 4)
    for saving in ("fixed_boxes", "simulator_first", "nav2_together", "slow_cameras")
}
AT_THE_TABLE = "arm_check --quality high --no-stop --start -3.2 -6.55 -1.5708 --item"
DETAILED = {
    "red-box": f"{AT_THE_TABLE} 'red box'",
    "blue-box": f"{AT_THE_TABLE} 'blue box'",
    "green-box": f"{AT_THE_TABLE} 'green box'",
    "follow-1": "follow_check --walk aisle --seed 1",
    "follow-2": "follow_check --walk aisle --seed 2",
    "follow-vanish": "follow_check --walk vanish",
    "follow-between": "follow_check --walk between",
    "people": "people_check",
}
STARTS = 3  # tries when navigation does not come up, which has nothing to do with the check
UP, NOT_UP = (
    re.compile(rf"lifecycle_manager_navigation.*{words}")
    for words in ("Managed nodes are active", "Aborting bringup")
)
# Or it says that it did, and some of its servers answer to nothing from the first second on.
HUNG, AT_ONCE = "say: My navigation has failed", 20.0  # s after it came up
TELLING = re.compile(r"\] \[(arm|mission)\]: |\] \[ERROR\]|\] \[FATAL\]")
OURS = re.compile(r"gz sim|/opt/ros/|/colcon/install/")


def chosen(checks: dict[str, str], only: str, repeat: int = 1) -> dict[str, str]:
    """All checks, or those named in `only`, each `repeat` times."""
    names = only.replace(",", " ").split() or list(checks)
    checks = checks | ON_REQUEST
    if unknown := set(names) - set(checks):
        raise SystemExit(
            f"no such check: {', '.join(sorted(unknown))}. There are {', '.join(checks)}"
        )
    if repeat == 1:
        return {name: checks[name] for name in names}
    return {f"{name}.{i}": checks[name] for name in names for i in range(1, repeat + 1)}


def row(name: str, folder: Path) -> dict:
    """What a check wrote, in the words of the table."""
    result = {"check": name, "passed": False, "contacts": "", "real time": "", "note": ""}
    if (note := folder / "note.txt").exists():
        result["note"] = note.read_text().strip()
    try:
        report = json.loads((folder / "report.json").read_text())
    except (OSError, ValueError):
        result["note"] = f"no result. {result['note']}".strip()
        return result
    contacts = report.get("collisions", [])
    if isinstance(contacts, dict):  # one list for each robot
        contacts = [contact for some in contacts.values() for contact in some]
    if "passed" not in report:
        result["note"] = f"measures only, no limit. {result['note']}".strip()
    result["passed"] = report.get("passed")
    result["contacts"] = len(contacts)
    result["real time"] = report.get("real_time_factor", "")
    return result


def summaries(out: Path) -> str:
    """What the checks that only measure have written for people to read."""
    found = sorted(out.glob("*/summary.md"))
    return "\n".join(f"### {file.parent.name}\n\n{file.read_text()}" for file in found)


def last_words(folder: Path, lines: int = 80) -> str:
    """What the robot said and did before the end. The very last lines are only of the shutdown."""
    log = folder / "launch.log"
    text = log.read_text(errors="replace") if log.exists() else ""
    return "\n".join([line[:600] for line in text.splitlines() if TELLING.search(line)][-lines:])


def table(rows: list[dict]) -> str:
    words = {True: "passed", False: "**failed**", None: "measured"}
    lines = ["| Check | Result | Contacts | Speed, 1 is real time | |", "|---|---|---|---|---|"]
    for r in rows:
        cells = r["check"], words[r["passed"]], r["contacts"], r["real time"], r["note"]
        lines.append(f"| {' | '.join(map(str, cells))} |")
    return "\n".join(lines)


def forebears() -> set[int]:
    """This program, the one that started it, and so on."""
    found, pid = set(), os.getpid()
    while pid > 0 and pid not in found:
        found.add(pid)
        try:  # the name, in brackets, may hold anything; the parent is the second field after it
            pid = int(Path(f"/proc/{pid}/stat").read_text().rpartition(")")[2].split()[1])
        except OSError:
            break
    return found


def left_behind() -> list[int]:
    """Programs of an earlier simulation: ours by name, started outside this terminal session. Not
    those that wait for this one, as a round does for a check that starts another."""
    found, ours = [], forebears()
    for entry in Path("/proc").glob("[0-9]*"):
        with contextlib.suppress(OSError):
            line = (entry / "cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace")
            pid = int(entry.name)
            if OURS.search(line) and os.getsid(pid) != os.getsid(0) and pid not in ours:
                found.append(pid)
    return found


def end(check: subprocess.Popen) -> None:
    """First politely, so that it closes its simulation; then whatever is left."""
    with contextlib.suppress(ProcessLookupError):
        os.killpg(check.pid, signal.SIGINT)
    with contextlib.suppress(subprocess.TimeoutExpired):
        check.wait(timeout=60)
    with contextlib.suppress(ProcessLookupError):
        os.killpg(check.pid, signal.SIGKILL)
    check.wait()
    clean_up()


def clean_up() -> None:
    """What a simulation that has ended leaves behind: programs that hang, and shared memory."""
    for pid in left_behind():
        with contextlib.suppress(ProcessLookupError):
            os.kill(pid, signal.SIGKILL)
    # A program that is killed leaves its shared memory behind. After hundreds of those the next
    # simulation did not start: its programs no longer saw each other.
    if not left_behind():
        for memory in Path("/dev/shm").glob("*fastrtps*"):
            memory.unlink(missing_ok=True)


def run(command: str, folder: Path, minutes: float) -> None:
    """One check. It is started again only if navigation did not come up; what those starts wrote
    stays as launch_1.log, check_1.log and so on."""
    folder.mkdir(parents=True, exist_ok=True)
    for stale in (*(folder / n for n in ("report.json", "note.txt")), *folder.glob("*_[0-9].log")):
        stale.unlink(missing_ok=True)
    words = ["ros2", "run", "rover_benchmark", *shlex.split(command), "--out", str(folder)]
    for start in range(1, STARTS + 1):
        launch, said = folder / "launch.log", folder / "check.log"
        launch.unlink(missing_ok=True)
        with said.open("w") as log:
            check = subprocess.Popen(words, stdout=log, stderr=log, start_new_session=True)
            deadline, up, aborted = time.monotonic() + 60 * minutes, math.inf, False
            late = False
            try:
                while check.poll() is None and time.monotonic() < deadline and not aborted:
                    time.sleep(1.0)
                    now = time.monotonic()
                    if now < up + AT_ONCE and launch.exists():
                        text = launch.read_text(errors="replace")
                        up = min(up, now) if UP.search(text) else up
                        aborted = bool(NOT_UP.search(text)) or HUNG in text
                late = check.poll() is None and not aborted
            finally:  # also when this program is told to end
                end(check)
        if late:
            (folder / "note.txt").write_text(f"stopped after {minutes:.0f} minutes\n")
        if not aborted:
            return
        (folder / "note.txt").write_text(f"navigation did not come up {start} times\n")
        if start < STARTS:
            for file in (launch, said):
                file.rename(folder / f"{file.stem}_{start}.log")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("what", choices=("plain", "detailed", "list", "table"),
                        help="run the plain or the detailed checks here; list the plain ones for "
                        "GitHub; or make the table of what is in --out")  # fmt: skip
    parser.add_argument("--only", default="", help="names of checks, otherwise all")
    parser.add_argument("--repeat", type=int, default=1)
    parser.add_argument("--minutes", type=float, default=40.0, help="at most, for one check")
    parser.add_argument("--out", type=Path, default=Path("out/round"))
    args = parser.parse_args()
    if args.what == "list":
        checks = chosen(PLAIN, args.only, args.repeat)
        print(json.dumps([{"name": name, "run": command} for name, command in checks.items()]))
        return 0
    if args.what == "table":
        rows = [
            row(folder.name, folder) for folder in sorted(args.out.iterdir()) if folder.is_dir()
        ]
    else:
        rows = []
        checks = DETAILED if args.what == "detailed" else PLAIN
        for name, command in chosen(checks, args.only, args.repeat).items():
            run(command, args.out / name, args.minutes)
            rows.append(row(name, args.out / name))
            print(table(rows[-1:]).splitlines()[-1], flush=True)
            if rows[-1]["passed"] is False:
                print(last_words(args.out / name), flush=True)
        (args.out / "table.md").write_text(table(rows) + "\n")
    print(table(rows))
    print(summaries(args.out))
    return 0 if rows and all(r["passed"] is not False for r in rows) else 1


if __name__ == "__main__":
    sys.exit(main())
