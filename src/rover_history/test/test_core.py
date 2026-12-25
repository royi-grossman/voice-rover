from rover_history import core


def history(tmp_path):
    return core.History(str(tmp_path / "h.db"))


def order(h, text, now, action=1, place="x"):
    h.command(text, action, place, 0.9, now, 1000 + now)


def test_a_mission_from_order_to_arrival(tmp_path):
    h = history(tmp_path)
    order(h, "go to area A", 1.0)
    assert h.status(core.NAVIGATING, "area A", 1.1, 1001.1)
    h.drove(1.5)
    h.at(0.0, 0.0)
    h.at(0.05, 0.0)
    h.at(1.0, 0.0)
    assert h.status(core.SUCCEEDED, "area A", 11.1, 1011.1)
    (m,) = h.recent()["missions"]
    assert (m["command"], m["places"], m["outcome"]) == ("go to area A", ["area A"], "done")
    assert (m["seconds"], m["metres"], m["route"]) == (10.0, 1.5, [[0.0, 0.0], [1.0, 0.0]])


def test_a_tour_is_one_mission_and_stop_ends_it(tmp_path):
    h = history(tmp_path)
    order(h, "patrol", 1.0, action=10)
    h.status(core.NAVIGATING, "area A", 1.1, 0)
    h.status(core.NAVIGATING, "area B", 40.0, 0)
    order(h, "stop", 50.0, action=3)
    h.status(core.IDLE, "", 50.1, 0)
    (m,) = h.recent()["missions"]
    assert (m["places"], m["outcome"]) == (["area A", "area B"], "stopped")
    assert [c["text"] for c in h.recent()["commands"]] == ["stop", "patrol"]


def test_a_new_order_splits_and_a_question_does_not(tmp_path):
    h = history(tmp_path)
    order(h, "go to area A", 1.0)
    h.status(core.NAVIGATING, "area A", 1.1, 0)
    order(h, "where are you", 20.0, action=7)
    h.status(core.NAVIGATING, "area A", 20.1, 0)
    order(h, "go to area B", 30.0)
    h.status(core.NAVIGATING, "area B", 30.1, 0)
    newest, first = h.recent()["missions"]
    assert (first["outcome"], newest["command"]) == ("replaced", "go to area B")


def test_what_the_robot_decides_itself_has_no_command(tmp_path):
    h = history(tmp_path)
    order(h, "go to area A", 1.0)
    h.status(core.DOCKING, "charging station", 100.0, 0)
    assert h.recent()["missions"][0]["command"] == ""


def test_survives_a_restart(tmp_path):
    h = history(tmp_path)
    h.status(core.EXPLORING, "", 1.0, 5.0)
    again = history(tmp_path)
    assert again.recent()["missions"][0]["outcome"] == "interrupted"


def test_long_routes_are_thinned_but_keep_their_end(tmp_path):
    h = history(tmp_path)
    h.status(core.NAVIGATING, "a", 1.0, 0)
    for i in range(1000):
        h.at(i * 0.25, 0.0)
    h.save(2.0)
    route = h.recent(points=100)["missions"][0]["route"]
    assert len(route) <= 101 and route[-1] == [249.75, 0.0]


def test_an_order_while_exploring_starts_a_new_mission(tmp_path):
    h = history(tmp_path)
    order(h, "explore", 1.0, action=2, place="")
    h.status(core.EXPLORING, "", 1.1, 0)
    order(h, "go to area A", 50.0)
    h.status(core.NAVIGATING, "area A", 50.1, 0)
    order(h, "explore", 60.0, action=2, place="")
    h.status(core.EXPLORING, "", 60.1, 0)
    commands = [(m["command"], m["outcome"]) for m in reversed(h.recent()["missions"])]
    assert commands == [
        ("explore", "replaced"),
        ("go to area A", "replaced"),
        ("explore", "running"),
    ]


def test_following_somebody_is_a_mission_of_its_own(tmp_path):
    h = history(tmp_path)
    order(h, "go to area A", 1.0)
    h.status(core.NAVIGATING, "area A", 1.1, 0)
    order(h, "follow me", 20.0, action=12, place="")
    h.status(core.FOLLOWING, "", 20.1, 0)
    h.status(core.FOLLOWING, "", 21.0, 0)
    order(h, "stop", 30.0, action=3)
    h.status(core.IDLE, "", 30.1, 0)
    newest, first = h.recent()["missions"]
    assert (first["outcome"], newest["command"], newest["outcome"]) == (
        "replaced",
        "follow me",
        "stopped",
    )


def test_a_status_with_a_place_before_the_first_mission(tmp_path):
    h = history(tmp_path)
    order(h, "go to area A", 1.0)
    assert not h.status(core.CHARGING, "charging station", 1.1, 0)
    assert h.status(core.NAVIGATING, "area A", 2.0, 0)
    assert h.recent()["missions"][0]["command"] == "go to area A"
