import math

from rover_order import core

SPOTS = {core.HERE: (0, 0), "a": (1, 0), "b": (2, 0), "c": (10, 0)}


def lengths(stops):
    return {(x, y): math.dist(SPOTS[x], SPOTS[y]) for x, y in core.pairs(stops)}


def test_the_shortest_order_is_found():
    said = ["c", "a", "b"]
    table = lengths(said)
    assert core.best(said, table) == ["a", "b", "c"]
    assert core.length(said, table) == 20.0
    assert core.announcement(said, ["a", "b", "c"], table) == (
        "I'll go to a, b and c: 10 metres instead of 20."
    )


def test_a_good_order_is_left_alone():
    table = lengths(["a", "b", "c"])
    assert core.best(["a", "b", "c"], table) == ["a", "b", "c"]
    assert core.announcement(["a", "b", "c"], ["a", "b", "c"], table).startswith("That is already")


def test_every_needed_path_is_asked_for_once():
    assert len(core.pairs(["a", "b", "c", "d"])) == 4 + 6
