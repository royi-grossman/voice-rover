from pathlib import Path

from rover_lights import core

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
    text = core.request("status_left", (0, 1, 0))
    assert 'name: "status_left_link_visual", parent_name: "status_left_link"' in text
    assert "emissive: {r: 0, g: 1, b: 0, a: 1}" in text
