import json
import re
from pathlib import Path

from prometheus_client import generate_latest

from rover_metrics import core

ROOT = Path(__file__).parents[3]


def value(metrics, name, **labels):
    return metrics.registry.get_sample_value(name, labels or None)


def test_counts_each_end_once_and_not_the_old_one():
    m = core.Metrics()
    m.status(4, 0.0)  # latched from before the start
    m.status(1, 5.0)
    m.status(4, 0.0)
    m.status(4, 0.0)
    assert value(m, "rover_missions_total", outcome="succeeded") == 1
    assert value(m, "rover_mission_state", state="succeeded") == 1
    assert value(m, "rover_mission_state", state="navigating") == 0


def test_distance_adds_steps_and_ignores_jumps():
    m = core.Metrics()
    for x in (0.0, 0.3, 0.7, 9.0, 9.2):
        m.position(x, 0.0)
    assert abs(value(m, "rover_distance_metres_total") - 0.9) < 1e-9


def test_the_dashboard_asks_only_for_what_is_served():
    served = generate_latest(core.Metrics().registry).decode()
    dashboard = json.loads((ROOT / "docker/metrics/dashboards/rover.json").read_text())
    queries = [t["expr"] for panel in dashboard["panels"] for t in panel["targets"]]
    assert queries
    for query in queries:
        name = re.search(r"rover_[a-z_]+", query).group()
        assert f"\n{name}" in served or served.startswith(name), name
