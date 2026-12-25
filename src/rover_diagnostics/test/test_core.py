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
