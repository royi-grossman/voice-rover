import pytest

from rover_benchmark import explore_check
from rover_benchmark.sim import load_layout, search_timeout


def report(**exploration) -> dict:
    return {
        "exploration": {"complete": True, "seconds": 2500.0, "allowed_seconds": 2688.0}
        | exploration,
        "map_error": {"p95_m": 0.08, "floor_mapped": 1.0},
        "place_errors_m": {"area a": 0.1},
    }


@pytest.mark.parametrize(("name", "seconds"), [("warehouse", 1152), ("warehouse_large", 2688)])
def test_the_time_allowed_grows_with_the_floor(name, seconds):
    assert explore_check.allowed_seconds(load_layout(name)) == seconds


def test_a_complete_run_in_time_passes():
    assert all(explore_check.checks(report()).values())


def test_a_longer_limit_does_not_make_a_late_run_pass():
    assert not explore_check.checks(report(seconds=2700.0))["in_time"]


@pytest.mark.parametrize("name, seconds", [("warehouse", 600.0), ("warehouse_large", 1400.0)])
def test_a_search_may_take_longer_in_a_larger_hall(name, seconds):
    assert search_timeout(load_layout(name)) == pytest.approx(seconds)
