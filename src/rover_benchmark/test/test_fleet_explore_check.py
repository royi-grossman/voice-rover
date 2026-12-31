import argparse
import json
import types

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


@pytest.mark.parametrize("fails, starts", [(0, 1), (2, 3), (3, 3)])
def test_the_fleet_check_starts_again_only_if_navigation_did_not_come_up(
    tmp_path, monkeypatch, fails, starts
):
    """And the log of every start is kept."""
    begun, cleaned = [], []

    def popen(command, **_):
        begun.append(command)
        failing = len(begun) <= fails
        aborts = "lifecycle_manager_navigation: Aborting bringup" if failing else ""
        (tmp_path / "launch.log").write_text(f"start {len(begun)} {aborts}")
        if not failing:
            (tmp_path / "report.json").write_text(json.dumps({"passed": False}))
        return types.SimpleNamespace(poll=lambda: None if failing else 0)

    monkeypatch.setattr(check.check_round.subprocess, "Popen", popen)
    monkeypatch.setattr(check.check_round.time, "sleep", lambda _: None)
    monkeypatch.setattr(check.check_round, "end", cleaned.append)
    report = check.fleet_check("/a/map", tmp_path)
    assert report["starts"] == len(begun) == len(cleaned) == starts and "/a/map" in begun[0]
    assert ("passed" in report) == (fails < 3)
    logs = [tmp_path / f"launch_{n}.log" for n in range(1, starts)] + [tmp_path / "launch.log"]
    assert [log.read_text().split()[1] for log in logs] == [str(n + 1) for n in range(starts)]


def test_the_fleet_check_starts_after_everything_of_the_exploring_is_gone(tmp_path, monkeypatch):
    done = []

    def explore(command, **_):
        assert "--then-fleet" not in command, "or it would start itself for ever"
        done.append("explored")
        (tmp_path / "report.json").write_text(json.dumps({**EXPLORED, "map_error": {"p95_m": 0.1}}))

    def fleet(folder, out):
        done.append("fleet")
        assert folder == str(tmp_path / "map")
        return {"passed": True}

    monkeypatch.setattr(check.subprocess, "run", explore)
    monkeypatch.setattr(check.check_round, "clean_up", lambda: done.append("clean"))
    monkeypatch.setattr(check, "fleet_check", fleet)
    monkeypatch.setattr(check, "finish", lambda passed: done.append(passed))
    check.explore_then_fleet(
        argparse.Namespace(out=tmp_path, layout="warehouse_large", seed=1, limit=60.0)
    )
    assert done == ["explored", "clean", "fleet", True]
