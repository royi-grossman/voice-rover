from rover_benchmark.time_split import split


def line(t, v=0.0, w=0.0, asked=0.0, guard="", state="EXPLORING"):
    return {"t": t, "x": 0.0, "y": 0.0, "v": v, "w": w, "asked_v": asked, "asked_w": 0.0,
            "guard": guard, "state": state}  # fmt: skip


def test_the_time_is_split_by_what_the_robot_did():
    rows = [
        line(0),  # waiting for the order does not count
        line(1, w=0.5),
        line(2, v=0.58),
        line(4, v=0.3),
        line(5, v=0.15, guard="near"),
        line(6, asked=0.5, guard="bumper"),
        line(9),
        line(10, state="HANDLING"),
        line(14, v=0.6),
        line(15),
        line(99),
    ]
    result = split(rows, 0.6)
    assert {name: kind["seconds"] for name, kind in result["kinds"].items()} == {
        "arm work": 4,
        "at speed": 3,
        "standing, held by the collision monitor": 3,
        "standing": 1,
        "turning on the spot": 1,
        "slowed by the collision monitor": 1,
        "slower: corners, narrow places, starting and stopping": 1,
    }
    assert result["seconds"] == 14 and result["stops"] == 1


def test_a_robot_that_never_moved():
    assert split([line(0), line(1)], 0.6) == {}
