import re
from pathlib import Path

import pytest

from rover_diagnostics import core


def test_rates():
    assert core.rate_level(9.8, 10.0) == (core.OK, "10 Hz")
    assert core.rate_level(4.0, 10.0)[0] == core.WARN
    assert core.rate_level(0.0, 10.0) == (core.ERROR, "no messages")


def test_names_the_missing_nodes():
    assert core.nodes_level(["a"], ["a", "b"]) == (core.ERROR, "missing: b")
    assert core.nodes_level(["a", "b", "c"], ["a", "b"])[0] == core.OK


def test_load():
    before = "cpu  100 0 0 100 0 0 0 0"
    after = "cpu  175 0 0 125 0 0 0 0"
    assert core.cpu_percent(before, after) == 75.0
    assert core.memory_percent("MemTotal: 100 kB\nMemAvailable: 25 kB\n") == 75.0
    assert core.load_level(95.0, 10.0)[0] == core.WARN


def rounds(servers, number, silent=(), states=None):
    for _ in range(number):
        for name in ("a", "b"):
            servers.asked(name)
            if name not in silent:
                servers.answered(name, (states or {}).get(name, "active"))


def test_a_server_that_dies_or_is_shut_down_is_named():
    servers = core.Servers(["a", "b"])
    rounds(servers, 3, silent="b")
    assert servers.level() == (core.WARN, "starting: b")
    rounds(servers, 9, silent="b")
    assert servers.level()[0] == core.WARN  # it has never worked: not a failure yet
    rounds(servers, 1)
    assert servers.level() == (core.OK, "all 2 servers active")
    rounds(servers, 4, silent="b")
    assert servers.level()[0] == core.OK
    rounds(servers, 1, silent="b", states={"a": "inactive"})
    assert servers.level() == (core.ERROR, "b does not answer, a is inactive")
    rounds(servers, 1)
    assert servers.level()[0] == core.OK


def test_the_servers_are_those_of_the_launch_file():
    launch = Path(__file__).parents[2] / "rover_navigation/launch/navigation.launch.py"
    block = launch.read_text().split("NAV2_NODES = [")[1].split("\n]")[0]
    assert tuple(re.findall(r'^    \("\w+", "(\w+)"', block, re.M)) == core.NAV2


def test_controllers_that_are_not_active_are_an_error():
    names = core.ARM_CONTROLLERS
    active = dict.fromkeys(names, "active")
    assert core.controllers_level(None, names)[0] == core.WARN
    assert core.controllers_level(active, names) == (core.OK, "all 1 active")
    assert core.controllers_level({"arm_controller": "inactive"}, names) == (
        core.ERROR,
        "arm_controller is inactive",
    )
    assert core.controllers_level({}, names) == (core.ERROR, "arm_controller is not loaded")


@pytest.mark.parametrize(
    ("launch", "names"),
    [
        ("rover_arm/launch/arm.launch.py", core.ARM_CONTROLLERS),
        ("rover_base/launch/base.launch.py", core.WHEEL_CONTROLLERS),
    ],
)
def test_the_controllers_are_those_that_are_started(launch, names):
    text = (Path(__file__).parents[2] / launch).read_text()
    assert all(f'"{name}"' in text for name in names)
