from types import SimpleNamespace

import pytest

from rover_benchmark.scenario import NAVIGATING, Scenario, StepFailed, answer_to
from rover_interfaces.msg import MissionStatus, VoiceCommand

GO, HOME = VoiceCommand.GO_TO, VoiceCommand.RETURN_HOME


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


@pytest.mark.parametrize(
    "question, action, place, answer",
    [
        ("Did you mean I should go to coffee corner?", GO, "coffee corner", "yes"),
        ("Did you mean I should go to area B?", GO, "area b", "yes"),
        ("Did you mean I should go to area B?", GO, "area d", "no"),
        ("Did you mean I should go home?", HOME, "", "yes"),
        ("Did you mean I should go home?", GO, "area d", "no"),
        ("Did you mean I should go to area B?", HOME, "", "no"),
        (
            "Did you mean I should go to coffee corner?",
            VoiceCommand.REMEMBER,
            "coffee corner",
            "no",
        ),
    ],
)
def test_the_user_says_yes_only_to_what_was_ordered(question, action, place, answer):
    assert answer_to(question, action, place) == answer


class Robot(SimpleNamespace):
    """Never understands the order, asks about `asks`, and sets off after a yes."""

    say, answer = Scenario.say, Scenario.answer

    def __init__(self, asks):
        super().__init__(asks=asks, heard=[], commands=[], said=[], statuses=[], utterances=[])
        self.user, self.driven_at_speech_end = None, 0.0

    def send_text(self, text):
        self.heard.append(text)
        self.commands.append(SimpleNamespace(action=0, place="", transcript=text))
        if text == "yes":
            self.statuses.append((0.0, NAVIGATING, self.asks.lower()))
        elif text != "no":
            self.said.append((0.0, f"Did you mean I should go to {self.asks}?"))
        return 1.0

    def spin_until(self, condition, timeout):
        return bool(condition())

    def wait(self, seconds):
        pass

    def stamp(self):
        return 0.0

    def still(self):
        return True


def test_a_yes_makes_a_garbled_order_count_and_is_reported():
    robot = Robot("area B")
    robot.say("go to area b", GO, "area b")
    assert robot.heard == ["go to area b", "yes"]
    (entry,) = robot.utterances
    assert not entry["understood"], "the sentence itself was not"
    assert (entry["answered"], entry["answer_heard"], entry["set_off"]) == ("yes", "yes", True)


def test_a_question_about_another_place_is_denied_and_the_order_repeated():
    robot = Robot("area B")
    with pytest.raises(StepFailed):
        robot.say("go to area d", GO, "area d")
    assert robot.heard == ["go to area d", "no"] * 3
