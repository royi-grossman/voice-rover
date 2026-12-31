import json
import subprocess

import pytest

pytest.importorskip("rclpy")
from rover_benchmark import fleet_explore_check as check  # noqa: E402

EXPLORED = {"passed": True, "checks": {"map": True}, "collisions": {"robot_1": [], "robot_2": []}}


def test_it_passes_only_if_the_fleet_check_did_too():
    good = {"passed": True, "collisions": {"robot_1": [], "robot_2": []}}
    assert check.with_fleet_check(EXPLORED, good)["passed"]
    assert not check.with_fleet_check({**EXPLORED, "passed": False}, good)["passed"]
    assert not check.with_fleet_check(EXPLORED, {})["passed"]
    bad = check.with_fleet_check(EXPLORED, {"passed": False, "collisions": {"robot_2": ["rack"]}})
    assert not bad["passed"] and bad["collisions"] == {"robot_1": [], "robot_2": ["rack"]}


@pytest.mark.parametrize("fails, starts", [(0, 1), (2, 3)])
def test_the_fleet_check_starts_again_only_if_navigation_did_not_come_up(
    tmp_path, monkeypatch, fails, starts
):
    begun = []

    def run(command, **_):
        begun.append(command)
        if len(begun) <= fails:
            (tmp_path / "launch.log").write_text("lifecycle_manager_navigation: Aborting bringup")
        else:
            (tmp_path / "report.json").write_text(json.dumps({"passed": False}))

    monkeypatch.setattr(subprocess, "run", run)
    assert check.fleet_check("/a/map", tmp_path) == {"passed": False, "starts": starts}
    assert len(begun) == starts and "/a/map" in begun[0]
