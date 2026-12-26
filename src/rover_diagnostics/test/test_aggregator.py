"""The real aggregator with the robot's configuration, fed with made-up reports."""

import subprocess
import time
from pathlib import Path

import pytest
import rclpy
import yaml
from ament_index_python.packages import get_package_prefix
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus

from rover_diagnostics import core

CONFIG = Path(__file__).parents[1] / "config"
OK, WARN, ERROR, STALE = (bytes([level]) for level in range(4))
OURS = [*core.SENSORS, *core.NODES, "Wheel controllers", "Navigation", "Computer"]


def named(file: str) -> list[str]:
    parts = yaml.safe_load((CONFIG / file).read_text())["/**"]["ros__parameters"]
    names = [n for p in parts.values() if isinstance(p, dict) for n in p.get("startswith", [])]
    return [name.removeprefix("diagnostics: ") for name in names]


def test_every_report_has_its_part():
    assert sorted(named("aggregator.yaml")) == sorted([*OURS, "controller_manager"])
    assert named("aggregator_arm.yaml") == ["Arm"]


@pytest.fixture
def node():
    rclpy.init()
    node = rclpy.create_node("test_aggregator")
    yield node
    node.destroy_node()
    rclpy.shutdown()


def test_the_worst_of_a_part_counts(node):
    files = [CONFIG / "aggregator.yaml", CONFIG / "aggregator_arm.yaml"]
    params = [word for file in files for word in ("--params-file", str(file))]
    program = Path(get_package_prefix("diagnostic_aggregator"), "lib/diagnostic_aggregator")
    command = [str(program / "aggregator_node"), "--ros-args", *params]
    seen: dict[str, bytes] = {}

    def on_report(msg: DiagnosticArray) -> None:
        seen.update({s.name: s.level for s in msg.status})

    node.create_subscription(DiagnosticArray, "/diagnostics_agg", on_report, 10)
    publisher = node.create_publisher(DiagnosticArray, "/diagnostics", 10)
    levels = {name: OK for name in OURS} | {"Lidar": WARN, "Navigation": ERROR}
    levels |= {"Arm nodes": OK, "Arm controllers": ERROR}
    del levels["Computer"]
    report = [DiagnosticStatus(name=f"diagnostics: {n}", level=v) for n, v in levels.items()]
    report += [
        DiagnosticStatus(name="lifecycle_manager_navigation: Nav2 Health", level=OK),
        DiagnosticStatus(name="controller_manager: Controllers Activity", level=OK),
    ]
    process = subprocess.Popen(command)
    try:
        deadline = time.monotonic() + 20.0
        while time.monotonic() < deadline and seen.get("/Rover/Sensors") != WARN:
            publisher.publish(DiagnosticArray(status=report))
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        process.terminate()
        process.wait(10)
    assert seen["/Rover/Sensors"] == WARN
    assert seen["/Rover/Sensors/Lidar"] == WARN
    assert seen["/Rover/Localisation"] == OK
    assert seen["/Rover/Navigation"] == ERROR
    assert seen["/Rover/Arm"] == ERROR
    assert seen["/Rover/Arm/Arm controllers"] == ERROR
    assert seen["/Rover/Wheels/Controllers Activity"] == OK
    assert seen["/Rover/Computer"] == STALE  # it never came
    assert seen["/Rover/Arm/Arm nodes"] == OK
    assert not [name for name in seen if "Nav2 Health" in name or "/Other" in name]
