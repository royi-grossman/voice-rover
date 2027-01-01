import itertools
import json
import math
import os
import subprocess
import sys
import time
from types import SimpleNamespace

import pytest

from rover_benchmark import load_check, processes, spots
from rover_benchmark.sim import load_layout
from rover_gazebo import layout as layout_lib
from rover_gazebo import world_gen
from rover_interfaces.msg import MissionStatus

LAYOUT = load_layout(load_check.HALL)
ARM = spots.parameters("rover_arm", "arm.yaml")


def piles(number):
    return load_check.boxes_in_piles(LAYOUT, number, ARM)


@pytest.mark.parametrize("number", [0, 50, 300])
def test_the_boxes_stand_in_piles_and_do_not_overlap(number):
    items = piles(number)
    assert len({i["name"] for i in items}) == number
    for a, b in itertools.combinations(items, 2):
        (ax, ay, az, _), (bx, by, bz, _) = a["pose"], b["pose"]
        side, height = a["size"][0], a["size"][2]
        aside = max(abs(ax - bx), abs(ay - by))  # the square is parallel to the walls
        assert aside >= side or abs(az - bz) >= height - 1e-6
    under = {
        (round(i["pose"][0], 3), round(i["pose"][1], 3), round(i["pose"][2], 3)) for i in items
    }
    assert all(z == 0.0 or (x, y, round(z - 0.12, 3)) in under for x, y, z in under)


def test_no_lane_leads_through_the_boxes_or_anything_else():
    things = [*layout_lib.all_boxes(LAYOUT), *load_check.solid(piles(300))]
    for places in load_check.LANES.values():
        (ax, ay, _), (bx, by, _) = places.values()
        for i in range(101):
            x, y = ax + (bx - ax) * i / 100, ay + (by - ay) * i / 100
            assert min(thing.distance(x, y) for thing in things) > 0.8


def test_the_lanes_keep_apart():
    ends = [[p[:2] for p in places.values()] for places in load_check.LANES.values()]

    def points(lane):
        (ax, ay), (bx, by) = lane
        return [(ax + (bx - ax) * i / 50, ay + (by - ay) * i / 50) for i in range(51)]

    for one, other in itertools.combinations(ends, 2):
        assert min(math.dist(a, b) for a in points(one) for b in points(other)) > 1.5


def test_the_world_has_the_boxes(tmp_path):
    layout = {**LAYOUT, "items": piles(50), "stations": []}
    text = world_gen.generate(layout, tmp_path, people=False, arm=True).read_text()
    assert text.count("<static>true</static>") < text.count("<model ") == text.count("</model>")
    assert text.count("<inertial>") == 50
    fixed = world_gen.generate(layout, tmp_path, people=False, arm=True, fixed_items=True)
    assert fixed.read_text().count("<static>true</static>") == text.count("<model ")


def test_a_program_and_its_robot_by_the_command_line():
    lib = "/colcon/install/rover_fleet/lib/rover_fleet/neighbours"
    words = ["/usr/bin/python3", lib, "--ros-args", "-r", "__ns:=/robot_2"]
    assert processes.name_of(words) == ("neighbours", "robot_2")
    assert processes.name_of([lib.replace("neighbours", "fleet_map")]) == ("fleet_map", "shared")
    assert processes.name_of(["ruby", "/opt/bin/gz", "sim", "-s"]) == ("gazebo", "shared")
    assert processes.name_of(["/usr/bin/python3", "/opt/ros/jazzy/bin/ros2", "launch", "a"]) == (
        "ros2 launch",
        "shared",
    )


def test_processor_time_of_a_session():
    code = "import time\nend = time.time() + 30\nwhile time.time() < end: pass"
    busy = subprocess.Popen([sys.executable, "-c", code], start_new_session=True)
    try:
        time.sleep(0.5)
        usage = processes.Usage(busy.pid)
        time.sleep(1.0)
        ((_, seconds),) = usage.seconds().items()
        assert 0.2 < seconds < 1.5
        assert sum(processes.memory(busy.pid).values()) > 1.0
        assert os.getpid() not in processes.of_session(busy.pid)
    finally:
        busy.kill()
        busy.wait()


def test_gazebo_by_what_its_threads_do():
    before = {7: ("ruby", 100), 8: ("llvmpipe-0", 0), 9: ("ruby", 50)}
    after = {7: ("ruby", 300), 8: ("llvmpipe-0", 100), 9: ("ruby", 110), 10: ("ruby", 20)}
    found = load_check.gazebo_parts(7, before, after, 200 / processes.TICKS)
    assert found == {"physics": 1.0, "sensor pictures": 0.8, "the rest": 0.1}


def test_the_nearest_thing_and_the_gap_between_robots():
    wall = layout_lib.Box("wall", 1.0, 0.0, 0.0, 0.2, 4.0, 1.0)
    track = [(0.0, -3.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)]
    gap, name = load_check.nearest_thing(track, [wall])
    assert (round(gap, 3), name) == (0.615, "wall")
    other = [(0.0, 0.0, 5.0, 0.0), (1.0, 0.0, 1.0, 0.0)]
    assert load_check.least_gap({"a": track, "b": other}) == 0.54
    assert load_check.least_gap({"a": track}) is None
    assert load_check.at(track, 0.9)[0] == 1.0


def test_what_counts_as_trouble_in_the_log():
    log = """[controller_server-20] [WARN] [1.0] [robot_1.controller_server]: Control loop missed \
its desired rate of 15.0000 Hz. Current loop rate is 9.0 Hz.
[controller_server-20] [WARN] [1.0] [robot_1.follow_path]: [follow_path] [ActionServer] Aborting \
handle.
[x-1] [ERROR] [1.0] [tf_help]: Transform data too old when converting from odom to map
[x-1] [INFO] [1.0] [mission]: on my way
"""
    counted = {"late_transforms": 1, "aborted_paths": 1, "missed_control_rate": 1, "no_plan": 0}
    assert load_check.troubles(log) == counted


def report(robots):
    programs = {f"robot_{n}": {"slam": 0.1, "nav": 0.2} for n in range(1, robots + 1)}
    drive = {"driven_m": 30.0, "arrived": 2, "gave_up": 0, "position_age_s": [0.1, 0.2, 0.3],
             "nearest_m": [0.5, "rack"]}  # fmt: skip
    return {
        "robots": robots, "boxes": 0, "computer": {"cores": 4, "processor": "x", "memory_gb": 16},
        "real_time_factor": 0.9, "simulated_s": 120.0, "cores_busy": 3.0,
        "cores_for_real_time": 3.3, "by_program": {**programs, "shared": {"gazebo": 1.5}},
        "gazebo_parts": {"physics": 1.5}, "came_up_after_s": [50, 60], "problem": "",
        "memory_mb": {"all": 900, "gazebo": 500, "each_robot": dict.fromkeys(programs, 200)},
        "log": dict.fromkeys(load_check.TROUBLE, 0), "driving": dict.fromkeys(programs, drive),
        "crashed_processes": [],
    }  # fmt: skip


def test_the_summary_is_short_and_says_what_is_missing():
    text = load_check.summary(report(1), report(4))
    assert "| - each robot, mean | 0.3 | 0.3 |" in text
    assert len(text) < 2500
    broken = load_check.summary(report(1), {"robots": 4, "boxes": 300, "problem": "no time"})
    assert "| Share of real time | 0.9 |  |" in broken
    assert "no time" in broken


@pytest.mark.parametrize("drives_before", [1, 2, 3, 4])
def test_everybody_goes_on_driving_when_the_measuring_begins(drives_before):
    """With an even number of drives before it, a robot was sent to where it stood."""
    told = []
    load = load_check.Load.__new__(load_check.Load)
    load.now = lambda: 100.0
    load.text = SimpleNamespace(publish=lambda msg: told.append(msg.data))
    robot = load_check.Driver("robot_3", SimpleNamespace(create_subscription=lambda *_: None))
    load.robots = {"robot_3": robot}

    def drive():
        before = len(told)
        load.keep_driving()
        assert len(told) == before + 1, "no order was given"
        robot.on_status(MissionStatus(state=MissionStatus.SUCCEEDED, place=robot.goal))
        return robot.ended[-1][1]

    places = [drive() for _ in range(drives_before)]
    load.forget()
    places += [drive() for _ in range(3)]
    assert all(a != b for a, b in itertools.pairwise(places))


def test_a_robot_that_stands_still_is_a_problem():
    drives = {"robot_1": {"driven_m": 70.0}, "robot_3": {"driven_m": 0.4}}
    assert load_check.stood_still(drives) == "robot_3 drove only 0.4 m"
    assert load_check.stood_still({"robot_1": {"driven_m": 70.0}}) == ""


def test_a_case_that_does_not_come_up_is_started_once_more(tmp_path, monkeypatch):
    written = tmp_path / "report.json"
    results = [{"problem": "no time"}, {"problem": "", "driving": {"robot_1": {}}}, {}]
    monkeypatch.setattr(load_check.check_round, "clean_up", lambda: None)
    monkeypatch.setattr(
        load_check.subprocess,
        "run",
        lambda *_, **__: written.write_text(json.dumps(results.pop(0))),
    )
    assert load_check.one([], written)["first_start"] == "no time"
    assert len(results) == 1
