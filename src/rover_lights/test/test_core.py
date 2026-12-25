from pathlib import Path

from gz.msgs10.visual_pb2 import Visual

from rover_lights import core, visual

URDF = Path(__file__).parents[2] / "rover_description/urdf/rover.urdf.xacro"


def test_colour_follows_the_state_and_headlamps_only_while_driving():
    driving, resting = core.lamps(core.NAVIGATING), core.lamps(0)
    assert driving["status_left"] == core.GREEN and driving["headlamp_left"] == core.HEADLAMP
    assert resting["status_right"] == core.WHITE and resting["headlamp_right"] == core.DARK
    assert core.lamps(core.PAUSED)["status_left"] == core.AMBER
    assert core.lamps(core.FAILED)["status_left"] == core.RED


def test_every_lamp_is_on_the_robot():
    urdf = URDF.read_text()
    for name in core.lamps(0):
        assert f'name="{name}"' in urdf, name


def test_request_names_the_link_and_its_visual():
    sent = visual.message(Visual(), "status_left", (0.0, 1.0, 0.0))
    assert (sent.name, sent.parent_name) == ("status_left_link_visual", "status_left_link")
    assert (sent.material.emissive.g, sent.material.emissive.a) == (1.0, 1.0)
