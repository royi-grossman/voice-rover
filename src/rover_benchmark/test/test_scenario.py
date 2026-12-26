from types import SimpleNamespace

from rover_benchmark.scenario import NAVIGATING, Scenario
from rover_interfaces.msg import MissionStatus


def test_pause_reaction_counts_from_the_first_time_it_was_said():
    robot = SimpleNamespace(
        statuses=[],
        said=[],
        driven=0.0,
        speed=0.3,
        status=SimpleNamespace(state=NAVIGATING),
        first_ended=0.0,
        still=None,
        still_since=None,
        search_timeout=600.0,
        spin_until=lambda condition, timeout: True,
        wait=lambda seconds: None,
        await_arrival=lambda place, since: None,
        area_error=lambda place: 0.0,
        heard_since=lambda index, fragment: True,
    )

    def say(text, action, place=""):
        if text != "pause":
            return 0.0
        # Said at 10 s, understood only when said again at 14 s.
        robot.first_ended, robot.still_since = 10.0, 14.5
        robot.status = SimpleNamespace(state=MissionStatus.PAUSED)
        return 14.0

    robot.say = say
    result = Scenario.pause_and_carry_on(robot, "area a")
    assert result["pause_reaction_s"] == 4.5
    assert not result["ok"]
