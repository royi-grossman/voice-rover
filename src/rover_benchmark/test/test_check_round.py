import json
import os
import re
import subprocess
import sys
from pathlib import Path

import pytest

from rover_benchmark import check_round

PROGRAMS = (Path(__file__).parents[1] / "setup.py").read_text()


def write(folder: Path, **report):
    folder.mkdir()
    (folder / "report.json").write_text(json.dumps(report))
    return folder


@pytest.mark.parametrize(
    "command",
    [
        *check_round.PLAIN.values(),
        *check_round.DETAILED.values(),
        *check_round.ON_REQUEST.values(),
    ],
)
def test_every_check_is_a_program(command):
    assert f'"{command.split()[0]} = ' in PROGRAMS


def test_nothing_detailed_runs_on_github():
    for name, command in check_round.PLAIN.items():
        assert "high" not in command, name
        # Their default is the detailed world.
        assert command.split()[0] not in ("follow_check", "people_check"), name


def test_github_can_read_the_list():
    file = Path(check_round.__file__)
    text = subprocess.check_output(
        [sys.executable, file, "list", "--only", "lane, fleet", "--repeat", "2"], text=True
    )
    assert [c["name"] for c in json.loads(text)] == ["lane.1", "lane.2", "fleet.1", "fleet.2"]


def test_an_unknown_name_is_refused():
    with pytest.raises(SystemExit, match="lanes"):
        check_round.chosen(check_round.PLAIN, "lanes")


def test_what_only_measures_runs_when_it_is_named():
    assert not [name for name in check_round.chosen(check_round.PLAIN, "") if "load" in name]
    named = check_round.chosen(check_round.PLAIN, "load-4-300 lane")
    assert named["load-4-300"] == "load_check --robots 4 --boxes 300"
    assert list(named) == ["load-4-300", "lane"]


def test_what_was_measured_is_shown_below_the_table(tmp_path):
    (tmp_path / "load-1-0").mkdir()
    (tmp_path / "load-1-0" / "summary.md").write_text("| a |\n")
    assert check_round.summaries(tmp_path) == "### load-1-0\n\n| a |\n"


def test_rows(tmp_path):
    good = write(tmp_path / "a", passed=True, collisions=[], real_time_factor=0.9)
    assert check_round.row("a", good)["passed"] is True
    fleet = write(tmp_path / "b", passed=False, collisions={"one": [{}], "two": []})
    assert check_round.row("b", fleet)["contacts"] == 1
    measured = check_round.row("c", write(tmp_path / "c", recall=0.98))
    assert measured["passed"] is None
    (tmp_path / "d").mkdir()
    assert check_round.row("d", tmp_path / "d")["passed"] is False
    text = check_round.table([check_round.row(n, tmp_path / n) for n in "abcd"])
    assert re.findall(r"passed|failed|measured", text)[:4] == [
        "passed", "failed", "measured", "failed"]  # fmt: skip
    assert "no result" in text


def test_after_a_failure_it_shows_what_the_robot_did_and_not_the_shutdown(tmp_path):
    arm = "[arm_node-60] [INFO] [17.5] [arm]: folding"
    stop = "[behavior_server-24] [INFO] [18.0] [behavior_server]: Destroying"
    (tmp_path / "launch.log").write_text("\n".join([arm] * 100 + [stop] * 100))
    assert check_round.last_words(tmp_path).splitlines() == [arm] * 80
    assert check_round.last_words(tmp_path / "none") == ""


CLOSES_NEVER = """
import threading, time
from rover_benchmark import sim
class Stuck:
    def destroy_node(self): time.sleep(600)
threading.Thread(target=time.sleep, args=(600,)).start()
sim.leave(Stuck(), patience=0.5)
print("result", flush=True)
sim.finish({passed})
"""


@pytest.mark.parametrize("passed", [True, False])
def test_a_check_ends_even_if_nothing_closes(passed):
    code = CLOSES_NEVER.replace("{passed}", str(passed))
    done = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, timeout=60)
    assert "result" in done.stdout
    assert done.returncode == (0 if passed else 1)


def test_a_program_that_waits_for_this_one_is_not_a_leftover():
    """A round starts fleet_explore_check in a session of its own, and that one cleans up too."""
    mine = check_round.forebears()
    assert {os.getpid(), os.getppid()} <= mine
    code = "from rover_benchmark import check_round as c; print(*c.forebears())"
    inner = subprocess.run(
        [sys.executable, "-c", code], capture_output=True, text=True, start_new_session=True
    )
    assert os.getpid() in map(int, inner.stdout.split())
