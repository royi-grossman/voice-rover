import time

from rover_schedule import core


def at(clock: str, day: int = 10) -> float:
    hour, minute = clock.split(":")
    return time.mktime((2026, 3, day, int(hour), int(minute), 0, 0, 0, -1))


def test_next_time_is_today_or_tomorrow():
    assert core.next_time("20:00", at("18:00")) == at("20:00")
    assert core.next_time("20:00", at("20:00")) == at("20:00", day=11)


def test_a_daily_order_comes_again_and_a_single_one_goes(tmp_path):
    schedule = core.Schedule(tmp_path / "s.json")
    assert schedule.request("daily 20:00", "patrol", at("18:00")) == (
        "I will patrol every day at 20:00."
    )
    schedule.request("in 120", "go to area a", at("18:00"))
    assert schedule.due(at("18:01")) == []
    assert schedule.due(at("18:02")) == ["go to area a"]
    assert schedule.due(at("20:00")) == ["patrol"]
    assert [job.due for job in schedule.jobs] == [at("20:00", day=11)]


def test_survives_a_restart_but_does_not_catch_up(tmp_path):
    core.Schedule(tmp_path / "s.json").request("at 20:00", "patrol", at("18:00"))
    again = core.Schedule(tmp_path / "s.json")
    assert len(again.jobs) == 1
    assert again.due(at("23:00")) == [] and again.jobs == []


def test_listing_clearing_and_asking_back(tmp_path):
    schedule = core.Schedule(tmp_path / "s.json")
    assert schedule.request("list", "", 0.0) == "Nothing is scheduled."
    assert "morning" in schedule.request("", "patrol", 0.0)
    schedule.request("daily 07:30", "patrol", at("18:00"))
    assert schedule.request("list", "", 0.0) == "Scheduled: patrol every day at 07:30."
    assert schedule.request("clear", "", 0.0) == "The schedule is empty now."
    assert core.Schedule(tmp_path / "s.json").jobs == []


def test_a_broken_file_is_an_empty_schedule(tmp_path):
    (tmp_path / "s.json").write_text("{nonsense")
    assert core.Schedule(tmp_path / "s.json").jobs == []


def test_an_order_is_announced_before_it_is_carried_out(tmp_path):
    schedule = core.Schedule(tmp_path / "s.json")
    schedule.request("at 20:15", "go to area a", at("20:00"))
    assert schedule.tick(at("20:15")) == (["It is 20:15. Going to area A."], [])
    assert schedule.tick(at("20:15") + 3) == ([], [])
    assert schedule.tick(at("20:15") + core.NOTICE) == ([], ["go to area a"])


def test_stop_reminds_once_of_what_is_still_to_come(tmp_path):
    schedule = core.Schedule(tmp_path / "s.json")
    assert schedule.stopped() == ""
    schedule.request("at 20:15", "patrol", at("20:00"))
    assert schedule.stopped() == (
        "I still have an order at 20:15. Say clear the schedule to drop it."
    )
    assert schedule.stopped() == ""
    schedule.request("daily 21:00", "patrol", at("20:00"))
    assert "2 orders, the next at 20:15" in schedule.stopped()
    assert len(schedule.jobs) == 2


def test_stop_during_the_announcement_calls_that_start_off(tmp_path):
    schedule = core.Schedule(tmp_path / "s.json")
    schedule.request("daily 20:15", "patrol", at("20:00"))
    assert schedule.tick(at("20:15"))[0] == ["It is 20:15. Time to patrol."]
    assert schedule.stopped().startswith("All right, I will not start that now. I still have")
    assert schedule.tick(at("20:16")) == ([], [])
    assert len(schedule.jobs) == 1
